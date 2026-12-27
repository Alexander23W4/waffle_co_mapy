"""自主探索实验。时间使用仿真秒，地图坐标和距离使用米。"""

import csv
from datetime import datetime
import json
from math import dist, isfinite
from pathlib import Path
from tempfile import mkdtemp

import cv2
import numpy as np
import yaml


def coverage(grid, bounds):
    """在固定任务范围内采样。尚未进入融合图的部分仍计入分母。"""
    if bounds is None or grid is None:
        return None
    left, bottom, right, top = bounds
    # 融合图按全局坐标轴对齐，覆盖率不随输出图的外接矩形扩张而改变。
    if abs(grid.yaw) > 1e-6:
        return None
    res = grid.resolution
    width = max(1, round((right - left) / res))
    height = max(1, round((top - bottom) / res))
    x = round((left - grid.x) / res)
    y = round((bottom - grid.y) / res)
    cells = grid.cells[max(0, y):max(0, y + height), max(0, x):max(0, x + width)]
    return np.count_nonzero(cells >= 0) / (width * height)


def evaluate(kind, stats, fraction, minimum):
    """结束后按未舍入的覆盖率判断是否达标。所有记录都保留实际里程。"""
    distances = [row['distance'] for row in stats.values()]
    maximum, total = max(distances), sum(distances)
    completed = kind == 'finished'
    qualified = (completed and fraction is not None and isfinite(fraction)
                 and fraction >= minimum and set(stats) == {'robot_0', 'robot_1', 'robot_2'}
                 and all(isfinite(d) and d >= 0 for d in distances))
    return dict(completed=completed, qualified=qualified, min_coverage=minimum,
                max_distance=maximum, total_distance=total, mean_distance=total / len(distances),
                score=maximum if qualified else None)


def result_text(fraction, result):
    ratio = f'{fraction:.4%}' if fraction is not None else '未知'
    outcome = '达标' if result['qualified'] else '未达标，本轮不计分'
    return (f"覆盖率 {ratio}（要求 ≥ {result['min_coverage']:.0%}），"
            f"最大行驶距离 {result['max_distance']:.2f} m，{outcome}")


class Completion:
    """只计连续空闲且停稳的时间，和候选点数量、覆盖率无关。"""

    def __init__(self, hold):
        if not isfinite(hold) or hold <= 0:
            raise ValueError('finish_hold 必须为正数')
        self.hold = hold
        self.reset()

    def reset(self):
        self.since = self.last = self.remaining = None
        self.reason = ''

    def update(self, now, state, stopped):
        if state != 'idle' or not stopped:
            self.reset()
            if state == 'idle':
                self.reason = '等待三车停稳及有效的里程计和地图源'
            return False
        self.reason = ''
        # 调度中断或仿真时钟回拨时，重新观察完整时间窗口。
        if self.since is None or now < self.last or now - self.last > 2.5:
            self.since = now
        self.last = now
        self.remaining = max(0., self.hold - (now - self.since))
        return self.remaining == 0.


def map_images(grid, tracks, colors):
    # PGM 顶行在图像上方，OccupancyGrid 首行在地图下方。
    cells = np.flipud(grid.cells)
    pgm = np.full(cells.shape, 205, np.uint8)
    pgm[cells == 0] = 254
    pgm[cells >= 50] = 0
    image = cv2.cvtColor(pgm, cv2.COLOR_GRAY2BGR)
    for path, color in zip(tracks.values(), colors):
        if not path:
            continue
        points = np.asarray([grid.index(p) for p in path], dtype=np.int32)
        points[:, 1] = len(cells) - 1 - points[:, 1]
        bgr = tuple(round(v * 255) for v in reversed(color))
        cv2.polylines(image, [points], False, bgr, 2, cv2.LINE_AA)
        cv2.circle(image, points[0], 4, bgr, 1, cv2.LINE_AA)
        cv2.circle(image, points[-1], 5, bgr, -1, cv2.LINE_AA)
    return pgm, image


class Experiment:
    def __init__(self, root, names, colors, settings, log):
        self.tracks = {n: [] for n in names}
        self.colors, self.settings, self.log = colors, settings, log
        self.started = None
        self.directory = self.saved = None
        self.error = ''
        self.files = []
        try:
            folder = Path(root).expanduser().resolve()
            folder.mkdir(parents=True, exist_ok=True)
            self.directory = Path(mkdtemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S_'),
                                          dir=folder))
            self.samples = self.csv('progress', [
                'sim_s', 'elapsed_s', 'state', 'coverage', 'known_m2', 'frontiers',
                'robot', 'x', 'y', 'distance_m', 'sent', 'succeeded', 'failed', 'cancelled',
                'goal_x', 'goal_y', 'remaining_m', 'waiting'])
            self.tasks = self.csv('tasks', [
                'robot', 'id', 'start_s', 'end_s', 'duration_s', 'goal_x', 'goal_y',
                'frontier_x', 'frontier_y', 'result', 'reason'])
            log.info(f'本轮实验目录 {self.directory}')
        except OSError as exc:
            self.io_error(exc)

    def csv(self, name, columns):
        stream = (self.directory / f'{name}.csv').open('x', encoding='utf-8', newline='',
                                                        buffering=1)
        self.files.append(stream)
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(columns)
        return writer

    def close(self):
        for stream in self.files:
            try:
                stream.close()
            except OSError as exc:
                self.error = str(exc)
                self.log.error(f'关闭记录文件失败。{exc}')
        self.files.clear()

    def io_error(self, exc):
        self.error = str(exc)
        self.log.error(f'实验记录写入失败，导航继续运行。{exc}')
        self.close()

    def task(self, name, number, job, now, result, reason):
        if self.files:
            try:
                self.tasks.writerow([name, number, job.started, now, round(now-job.started, 3),
                                     *job.target.point, *job.target.frontier, result, reason])
            except OSError as exc:
                self.io_error(exc)

    def sample(self, now, state, poses, stats, jobs, waiting, metrics):
        for name, counts in stats.items():
            path = self.tracks[name]
            if name in poses and (not path or dist(path[-1], poses[name]) >= 0.05):
                path.append(poses[name])
            if not self.files:
                continue
            job = jobs.get(name)
            try:
                self.samples.writerow([
                    now, metrics['elapsed_s'], state, metrics['coverage'], metrics['known_m2'],
                    metrics['frontiers'], name, *poses.get(name, ('', '')),
                    round(counts['distance'], 4), counts['sent'], counts['succeeded'],
                    counts['failed'], counts['cancelled'], *(job.target.point if job else ('', '')),
                    job.remaining if job else '', waiting.get(name, '')])
            except OSError as exc:
                self.io_error(exc)

    def save(self, kind, grid, metrics, stats, jobs):
        if grid is None:
            raise ValueError('尚未收到融合地图')
        if self.directory is None:
            raise ValueError('实验目录不可用')
        # 每次快照使用独立目录，最后写入 summary.json 作为已完整写出的标志。
        folder = Path(mkdtemp(prefix=kind + '_', dir=self.directory))
        pgm, image = map_images(grid, self.tracks, self.colors)
        for filename, pixels in [('map.pgm', pgm), ('tracks.png', image)]:
            if not cv2.imwrite(str(folder / filename), pixels):
                raise OSError(f'无法保存 {filename}')
        metadata = dict(image='map.pgm', mode='trinary', resolution=grid.resolution,
                        origin=[grid.x, grid.y, grid.yaw], negate=0, occupied_thresh=0.65,
                        free_thresh=0.196)
        (folder / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')
        totals = {k: sum(row[k] for row in stats.values())
                  for k in ('distance', 'sent', 'succeeded', 'failed', 'cancelled')}
        report = dict(kind=kind, **metrics, totals=totals, robots=stats,
                      evaluation=evaluate(kind, stats, metrics['coverage'], self.settings['min_coverage']),
                      active_goals={n: j.target.point for n, j in jobs.items()},
                      settings=self.settings, recording_error=self.error)
        pending = folder / 'summary.tmp'
        pending.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        pending.replace(folder / 'summary.json')
        self.saved = folder
        self.log.info(f"已保存 {folder}，总里程 {totals['distance']:.2f} m，"
                      f"到达 {totals['succeeded']} 次，失败 {totals['failed']} 次")
        if kind == 'finished':
            for name, counts in stats.items():
                self.log.info(f"{name} 里程 {counts['distance']:.2f} m")
            self.log.info(f"实验结束，用时 {metrics['elapsed_s']:.1f} 仿真秒，"
                          + result_text(metrics['coverage'], report['evaluation']))
        return folder
