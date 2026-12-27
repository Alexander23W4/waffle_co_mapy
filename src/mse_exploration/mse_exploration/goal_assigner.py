"""多机器人自主探索。仅通过 Nav2 动作发目标，暂停时只取消本节点的任务。"""

from dataclasses import asdict, dataclass
import json
from math import atan2, cos, dist, isfinite, sin
import signal
from time import monotonic

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from ros_gz_interfaces.srv import ControlWorld
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .experiment import Completion, Experiment, coverage, evaluate
from .frontiers import Grid, History, Settings, Target
from .strategy import decide


def as_grid(msg):
    info = msg.info
    p, q = info.origin.position, info.origin.orientation
    x, y, yaw = p.x, p.y, 2 * atan2(q.z, q.w)
    return Grid(np.asarray(msg.data).reshape(info.height, info.width),
                info.resolution, x, y, yaw)


def make_goal(target, stamp):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = stamp
    p, f = target.point, target.frontier
    yaw = atan2(f[1]-p[1], f[0]-p[0])
    goal.pose.pose.position.x, goal.pose.pose.position.y = map(float, p)
    goal.pose.pose.orientation.z = sin(yaw/2)
    goal.pose.pose.orientation.w = cos(yaw/2)
    return goal


@dataclass
class Job:
    target: Target
    started: float
    moved: float
    position: tuple
    handle: object = None
    reason: str = ''
    cancel_sent: bool = False
    remaining: float | None = None
    best: float | None = None
    last_gain: float | None = None

    def feedback(self, remaining, now):
        # 尚无有效规划时 Nav2 可能报告 0。只认可累计缩短至少 0.5 米的进展，
        # 避免重规划时距离来回波动导致超时计时不断重置。
        if not isfinite(remaining) or remaining <= 0:
            return
        self.remaining = remaining
        if self.best is None or remaining <= self.best - 0.5:
            self.best, self.last_gain = remaining, now

    def timeout(self, pos, now, cfg):
        if now - (self.last_gain if self.last_gain is not None else self.started) >= cfg.goal_timeout:
            return 'timeout'
        if pos is not None and dist(pos, self.position) >= cfg.progress_distance:
            self.position, self.moved = pos, now
        if now - self.moved >= cfg.progress_timeout:
            return 'stuck'
        return ''


class Explorer(Node):
    def __init__(self):
        super().__init__('goal_assigner')
        self.names = self.declare_parameter('robot_names', ['robot_0']).value
        self.enabled = self.declare_parameter('autostart', True).value
        self.cfg = Settings(**{k: self.declare_parameter(k, v).value
                               for k, v in asdict(Settings()).items()})
        # 仅约束候选和落点，保留原始融合地图以便诊断 SLAM 漂移。
        bounds = self.declare_parameter('exploration_bounds', [0.0] * 4).value
        if (len(bounds) != 4 or not all(map(isfinite, bounds)) or
                (any(bounds) and (bounds[0] >= bounds[2] or bounds[1] >= bounds[3]))):
            raise ValueError('exploration_bounds 应为 [xmin, ymin, xmax, ymax]')
        self.bounds = tuple(bounds) if any(bounds) else None
        self.completion = Completion(self.declare_parameter('finish_hold', 15.).value)
        self.minimum = self.declare_parameter('min_coverage', 0.95).value
        if not 0 < self.minimum <= 1:
            raise ValueError('min_coverage 应在 (0, 1] 内')
        self.limit = self.declare_parameter('experiment_timeout', 1200.).value
        if not isfinite(self.limit) or self.limit <= 0:
            raise ValueError('experiment_timeout 必须是正数')
        self.colors = [(0.03, 0.76, 0.65), (1., 0.52, 0.04), (0.20, 0.46, 1.)]
        self.run = Experiment(self.declare_parameter('results_dir', 'results').value,
                              self.names, self.colors, dict(
                                  **asdict(self.cfg), bounds=self.bounds, experiment_timeout=self.limit,
                                  finish_hold=self.completion.hold,
                                  min_coverage=self.minimum,
                                  laser_range=self.declare_parameter('laser_range', 30.).value),
                              self.get_logger())
        self.motion = {}
        self.fraction = None
        self.state = 'waiting'
        self.ended = None
        self.save_error = ''
        self.waiting = {}
        self.history = History(self.names, self.cfg.failure_limit)
        self.frames = Buffer()
        self.listener = TransformListener(self.frames, self)
        self.jobs = {}
        self.costs = {}
        self.map = None
        self.frontiers = []
        self.known = 0
        self.previous = {}
        self.stats = {n: dict(distance=0., sent=0, succeeded=0, failed=0, cancelled=0, last_success=0) for n in self.names}
        self.actions, self.managers, self.probes = {}, {}, {}
        self.active = set()
        self.ready_after = dict.fromkeys(self.names, 0.)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        for name in self.names:
            self.actions[name] = ActionClient(self, NavigateToPose, f'/{name}/navigate_to_pose')
            self.managers[name] = self.create_client(
                Trigger, f'/{name}/lifecycle_manager_navigation/is_active')
            self.create_subscription(
                OccupancyGrid, f'/{name}/global_costmap/costmap',
                lambda m, n=name: self.on_cost(n, m), qos)
            self.create_subscription(Odometry, f'/{name}/odom',
                                     lambda m, n=name: self.on_odom(n, m), qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/exploration/status', qos)
        self.markers = self.create_publisher(MarkerArray, '/exploration/markers', qos)
        self.world = self.create_client(ControlWorld, '/world/maze/control')
        self.create_service(SetBool, '/exploration/set_enabled', self.set_enabled)
        self.create_service(Trigger, '/exploration/save_results', self.save_results)
        self.create_timer(1.0, self.tick)
        self.get_logger().info('等待融合地图、TF、各车代价地图和 Nav2 激活')

    def seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_map(self, msg):
        if self.ended is None and msg.header.frame_id == 'map' and msg.data:
            self.map = as_grid(msg)
            self.known = int(np.count_nonzero(self.map.cells >= 0))
            self.fraction = coverage(self.map, self.bounds)

    def on_cost(self, name, msg):
        if msg.header.frame_id == 'map' and msg.data:
            self.costs[name] = as_grid(msg)

    def on_odom(self, name, msg):
        v = msg.twist.twist
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        quiet = abs(v.linear.x) < 0.01 and abs(v.angular.z) < 0.03
        # 检查每一帧里程计，避免漏掉两次 tick 之间的短暂移动。
        if not quiet or (name in self.motion and stamp - self.motion[name][0] >= 1.):
            self.completion.reset()
        self.motion[name] = (stamp, quiet)
        p = msg.pose.pose.position
        point = (p.x, p.y)
        step = dist(self.previous.get(name, point), point)
        if self.ended is None and (step > 0.001 or name not in self.previous):
            self.stats[name]['distance'] += step
            self.previous[name] = point

    def positions(self):
        poses = {}
        for name in self.names:
            try:
                tf = self.frames.lookup_transform('map', name + '/base_footprint', Time())
            except TransformException:
                continue
            if self.seconds() - Time.from_msg(tf.header.stamp).nanoseconds / 1e9 < 2.0:
                p = tf.transform.translation
                poses[name] = p.x, p.y
        return poses

    def ready(self, poses):
        now = self.seconds()
        for name, manager in self.managers.items():
            if name not in self.active:
                request, sent = self.probes.get(name, (None, now))
                if request is not None and request.done():
                    if not request.exception() and request.result().success:
                        self.active.add(name)
                    del self.probes[name]
                elif request is not None and now - sent >= 3.0:
                    # DDS 发现服务时可能丢失一次服务回复，不能永久阻塞整队。
                    manager.remove_pending_request(request)
                    del self.probes[name]
                elif request is None and manager.service_is_ready():
                    self.probes[name] = (manager.call_async(Trigger.Request()), now)
            missing = []
            if name not in self.active or not self.actions[name].server_is_ready():
                missing.append('Nav2')
            if name not in poses:
                missing.append('TF')
            if name not in self.previous:
                missing.append('里程计')
            if name not in self.costs or not np.any(self.costs[name].cells == 0):
                missing.append('全局代价地图')
            if missing:
                self.waiting[name] = '等待' + '、'.join(missing)
        return self.map is not None and not self.waiting

    def set_enabled(self, request, response):
        if self.ended is not None:
            response.success, response.message = True, '本轮已结束，车辆保持停止'
            return response
        self.completion.reset()
        self.enabled = request.data
        if not self.enabled:
            self.pause()
        response.success = True
        response.message = '已启用探索' if self.enabled else '已暂停分配，正在取消探索目标'
        return response

    def pause(self, reason='paused'):
        for name, job in self.jobs.items():
            job.reason = reason
            self.cancel(name, job)

    def stop_exploration(self):
        self.enabled = False
        self.pause('interrupted')
        started, stamp = monotonic(), self.seconds()
        while self.jobs and rclpy.ok() and monotonic() - started < 1.5:
            rclpy.spin_once(self, timeout_sec=0.05)
            if stamp is not None and monotonic() - started >= 0.3:
                # 暂停时控制器仍在等待下一次 10 Hz 回调。只在退出时请求有限步进。
                if self.jobs and self.seconds() == stamp and self.world.service_is_ready():
                    request = ControlWorld.Request()
                    request.world_control.pause = True
                    request.world_control.multi_step = 150  # maze.sdf 每步 1 ms
                    self.get_logger().info('仿真时钟已停，推进 150 步以完成导航取消')
                    self.world.call_async(request)
                stamp = None

    def cancel(self, name, job):
        if job.handle is not None and not job.cancel_sent:
            job.cancel_sent = True
            self.get_logger().info(f'{name} 取消目标 {job.reason}')
            job.handle.cancel_goal_async()

    def send(self, name, target, robot_pos, now):
        job = Job(target, now, now, robot_pos)
        self.jobs[name] = job
        goal = make_goal(target, self.get_clock().now().to_msg())
        future = self.actions[name].send_goal_async(
            goal, feedback_callback=lambda msg: job.feedback(
                msg.feedback.distance_remaining, self.seconds()))
        future.add_done_callback(lambda f: self.accept(name, job, f))
        self.stats[name]['sent'] += 1
        x, y = target.point
        self.get_logger().info(f'{name} 分配目标 ({x:.2f}, {y:.2f}) m')

    def accept(self, name, job, future):
        if self.jobs.get(name) is not job:
            return
        if future.exception() or not future.result().accepted:
            self.finish(name, job, False, 'rejected')
            return
        job.handle = future.result()
        result = job.handle.get_result_async()
        result.add_done_callback(lambda f: self.result(name, job, f))
        # 暂停请求可能先于 Nav2 的目标确认到达。
        if job.reason:
            self.cancel(name, job)

    def result(self, name, job, future):
        status = future.result().status if not future.exception() else GoalStatus.STATUS_UNKNOWN
        self.finish(name, job, status == GoalStatus.STATUS_SUCCEEDED, str(status))

    def finish(self, name, job, success, reason):
        if self.jobs.get(name) is not job:
            return
        del self.jobs[name]
        now = self.seconds()
        cancelled = job.reason in ('paused', 'interrupted', 'timed_out')
        result = 'cancelled' if cancelled else ('succeeded' if success else 'failed')
        self.run.task(name, self.stats[name]['sent'], job, now, result, job.reason or reason)
        if cancelled:
            self.stats[name]['cancelled'] += 1
            return
        self.history.record(name, job.target.point, success, now)
        self.ready_after[name] = now + 1.0
        self.stats[name]['succeeded' if success else 'failed'] += 1
        if success:
            self.stats[name]['last_success'] = self.stats[name]['sent']
            self.get_logger().info(f'{name} 已到达，等待地图更新')
        else:
            self.get_logger().warn(f'{name} 目标失败 {job.reason or reason}，避开该区域并重新分配')

    def metrics(self, now):
        if self.ended is not None:
            now = self.ended
        return dict(state=self.state, sim_s=now,
                    elapsed_s=round(now - self.run.started, 2) if self.run.started is not None else 0.,
                    coverage=self.fraction, known=self.known,
                    known_m2=round(self.known * self.map.resolution**2, 3) if self.map else 0.,
                    frontiers=len(self.frontiers), time_limit_s=self.limit)

    def save(self, kind):
        try:
            folder = self.run.save(kind, self.map, self.metrics(self.seconds()),
                                   self.stats, self.jobs)
            self.save_error = ''
            return True, str(folder)
        except (OSError, ValueError, cv2.error) as exc:
            self.save_error = str(exc)
            self.get_logger().error(f'保存实验结果失败。{exc}')
            return False, str(exc)

    def save_results(self, request, response):
        response.success, response.message = self.save('snapshot')
        return response

    def algorithm_warning(self, message):
        self.get_logger().warn(f'student_algorithm.py · {message}', throttle_duration_sec=3.)

    def tick(self):
        now = self.seconds()
        if self.ended is not None:
            self.show(self.state, now)
            return
        poses = self.positions()
        if self.run.started is not None and now - self.run.started >= self.limit:
            self.enabled = False
            self.ended = now
            self.state = 'timed_out'
            self.pause('timed_out')
            self.get_logger().warn('已到实验时限，取消剩余任务，本轮无成绩')
            self.run.sample(now, self.state, poses, self.stats, self.jobs, self.waiting, self.metrics(now))
            self.save('timed_out')
            self.show(self.state, now)
            return
        for name, job in self.jobs.items():
            if not job.reason:
                # 用连续的 odom 判断实际位移，避免 SLAM 回环修正被误计为车辆移动。
                job.reason = job.timeout(self.previous.get(name), now, self.cfg)
            if job.reason:
                self.cancel(name, job)
        state = 'paused' if not self.enabled else 'waiting'
        self.waiting = {}
        if self.enabled and self.ready(poses):
            # 从第一次有条件决策开始计时，空列表和暂停分配均不会重置时限。
            if self.run.started is None:
                self.run.started = now
            available = {n: self.costs[n] for n in self.names
                         if n not in self.jobs and now >= self.ready_after[n]}
            busy = {n: job.target for n, job in self.jobs.items()}
            self.frontiers, targets = decide(
                self.map, poses, self.stats, available, busy, self.history, now, self.cfg,
                self.bounds, self.waiting, self.algorithm_warning)
            if targets is not None:
                for name, target in targets.items():
                    self.send(name, target, self.previous[name], now)
                state = 'exploring' if self.jobs else 'idle'
        stopped = (len(self.motion) == len(self.names) and
                   all(quiet and 0 <= now - t < 1. for t, quiet in self.motion.values())
                   and self.count_publishers('/map') > 0)
        done = self.completion.update(now, state, stopped)
        if self.completion.since == now:
            self.get_logger().info(f'无新目标、无在途任务且三车停稳，开始观察 {self.completion.hold:g} 秒')
        self.state = 'finished' if done else state
        self.run.sample(now, self.state, poses, self.stats, self.jobs, self.waiting, self.metrics(now))
        if done:
            self.ended = now
            self.save('finished')
        self.show(self.state, now)

    def show(self, state, now):
        goals = {n: job.target.point for n, job in self.jobs.items()}
        data = dict(separation=self.cfg.goal_separation, goals=goals, waiting=self.waiting,
                    robots=self.stats, cancelling=[n for n, j in self.jobs.items() if j.reason],
                    progress={n: dict(remaining=j.remaining, since_move=round(now-j.moved, 1),
                                      reason=j.reason) for n, j in self.jobs.items()})
        data.update(self.metrics(now))
        data['evaluation'] = evaluate(state, self.stats, self.fraction, self.minimum)
        data.update(finish_remaining=self.completion.remaining,
                    finish_reason=self.completion.reason, results_dir=str(self.run.directory or ''),
                    last_saved=str(self.run.saved or ''), recording_error=self.save_error or self.run.error)
        self.status.publish(String(data=json.dumps(data)))
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def marker(index, ns, color, size):
            m = Marker(id=index, ns=ns, type=Marker.SPHERE_LIST, action=Marker.ADD)
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.pose.orientation.w = 1.
            m.scale.x = m.scale.y = size
            m.scale.z = 0.05
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 0.95
            markers.markers.append(m)
            return m

        points = marker(0, 'frontiers', (0.84, 0.12, 0.73), 0.17)
        if self.frontiers:
            points.points = [Point(x=x, y=y, z=0.06) for x, y in self.frontiers]
        else:
            points.action = Marker.DELETE
        for i, name in enumerate(self.names):
            color = self.colors[i % len(self.colors)]
            path = self.run.tracks[name]
            if len(path) >= 2:
                track = marker(i, 'tracks', color, 0.04)
                track.type = Marker.LINE_STRIP
                track.points = [Point(x=x, y=y, z=0.02) for x, y in path]
            m = marker(i, name, color, 0.38)
            if name in goals:
                x, y = goals[name]
                m.points = [Point(x=x, y=y, z=0.09)]
            else:
                m.action = Marker.DELETE
        self.markers.publish(markers)


def main():
    cv2.setNumThreads(1)
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    # 即使由后台 launch 启动或仿真时钟已停止，也要在主线程完成记录。
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Explorer()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.stop_exploration()
        if node.ended is None and node.map is not None:
            for name, job in list(node.jobs.items()):
                node.finish(name, job, False, 'interrupted')
            node.state = 'interrupted'
            node.save('interrupted')
        node.run.close()
        for name, counts in node.stats.items():
            print(f"{name} 里程 {counts['distance']:.2f} m，到达 {counts['succeeded']} 次", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
