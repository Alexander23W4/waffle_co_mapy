"""只读检查自主探索状态。--observe 等待地图扩展、各车运动和自动换点。"""

import argparse
from itertools import combinations
import json
from math import dist
from time import monotonic

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .experiment import result_text


def describe(data):
    print(f"状态 {data['state']}，已知 {data['known']} 格，前沿候选 {data['frontiers']} 个")
    if 'elapsed_s' in data:
        ratio = data['coverage']
        percentage = f'{ratio:.2%}' if ratio is not None else '未计算'
        print(f"实验用时 {data['elapsed_s']:.1f} 仿真秒，范围内已知 {percentage}，"
              f"全图已知面积 {data['known_m2']:.2f} m²")
    if data.get('results_dir'):
        print(f"本轮记录 {data['results_dir']}")
    if data.get('last_saved'):
        print(f"最近保存 {data['last_saved']}")
    if data.get('recording_error'):
        print(f"记录异常 {data['recording_error']}")
    if data['state'] == 'finished':
        print('已达到探索结束条件，停止派发新目标')
        if 'evaluation' in data:
            print(result_text(data['coverage'], data['evaluation']))
    elif data['state'] == 'timed_out':
        print('实验超时，本轮无成绩')
    elif data['state'] == 'idle':
        if data.get('finish_reason'):
            print(data['finish_reason'])
        elif data.get('finish_remaining') is not None:
            print(f"正在确认探索结束，剩余 {data['finish_remaining']:.1f} 仿真秒")
        elif data['frontiers'] == 0:
            print('当前没有符合条件的探索前沿，等待地图更新')
        else:
            print('暂未分配目标，可能在等待地图更新、可达目标或失败区域冷却')
    for name, counts in data['robots'].items():
        goal = data['goals'].get(name)
        text = f'({goal[0]:.2f}, {goal[1]:.2f})' if goal else '等待分配'
        if data['state'] in ('finished', 'timed_out'):
            text = '本轮结束'
        if name in data.get('waiting', {}):
            text += '，' + data['waiting'][name]
        elif not goal and data['state'] == 'exploring' and not data['frontiers']:
            text += '，暂无新前沿，其他车辆仍在执行已有任务'
        progress = data.get('progress', {}).get(name)
        if progress:
            if progress['reason']:
                text += f"，正在取消 ({progress['reason']})"
            if progress['remaining'] is not None:
                text += f"，剩余路径 {progress['remaining']:.1f} m"
            text += f"，距上次有效位移 {progress['since_move']:.1f} s"
        print(f"{name} 目标 {text}，里程 {counts['distance']:.2f} m，"
              f"已发 {counts['sent']}，到达 {counts['succeeded']}，失败 {counts['failed']}")


def progressed(start, data):
    before = start['robots']
    moved = all(row['distance'] - before[n]['distance'] > 0.3
                for n, row in data['robots'].items())
    reassigned = any(row['succeeded'] > before[n]['succeeded'] and
                     row['sent'] > row['last_success']
                     for n, row in data['robots'].items())
    return moved and reassigned and data['known'] > start['known']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--until-finished', action='store_true', help='等待本轮结束并检查保存结果')
    mode.add_argument('--observe', action='store_true', help='观察一轮，不向车辆发指令')
    parser.add_argument('--timeout', type=float, help='观察时限，单位为实际秒')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('check_exploration')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest = {}
    node.create_subscription(String, '/exploration/status',
                             lambda msg: latest.update(state=json.loads(msg.data)), qos)
    node.create_subscription(OccupancyGrid, '/map',
                             lambda msg: latest.update(frame=msg.header.frame_id), qos)
    start = None
    timeout = args.timeout if args.timeout is not None else (1800. if args.until_finished else 120.)
    deadline = monotonic() + (timeout if args.observe or args.until_finished else 25.)
    next_report = 0.
    try:
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            data = latest.get('state')
            if data and not (args.observe or args.until_finished) and data['state'] == 'waiting':
                describe(data)
                return 0
            if not data or latest.get('frame') != 'map' or data['state'] == 'waiting':
                continue
            if data['state'] == 'timed_out':
                describe(data)
                return 1
            goals = data['goals']
            if any(dist(a, b) < data['separation'] for a, b in combinations(goals.values(), 2)):
                raise RuntimeError('探索目标间距不足')
            if args.until_finished:
                if data['state'] == 'finished':
                    describe(data)
                    if data.get('recording_error') or not data.get('last_saved'):
                        raise RuntimeError('已结束，请检查实验记录和地图是否写入')
                    return 0
                if monotonic() >= next_report:
                    describe(data)
                    next_report = monotonic() + 30.
                continue
            if start is None:
                describe(data)
                start = data
                if not args.observe:
                    return 0
            if data['state'] == 'finished' and not progressed(start, data):
                raise RuntimeError('本轮已结束，无法继续观察自动换点')
            if data['state'] == 'paused':
                raise RuntimeError('探索已暂停，恢复后再观察')
            if progressed(start, data):
                describe(data)
                print('各车已运动，融合图已扩展，已验证到达后自动分配新目标')
                return 0
        if 'state' in latest:
            describe(latest['state'])
        raise RuntimeError('未在时限内观察到全部条件，请检查地图、任务分配和车辆状态')
    except RuntimeError as exc:
        print(f'检查中止，{exc}')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
