from math import dist
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
import pytest

from mse_exploration.frontiers import (
    Grid, History, Settings, Target, build_candidates, reachable, viewpoint,
)
from mse_exploration.goal_assigner import Explorer, Job, make_goal


def area():
    return Grid(np.zeros((100, 140), dtype=np.int8), 0.05, -3.5, -2.5)


def test_grid_round_trip():
    grid = area()
    grid.yaw = 0.37
    for index in ((0, 0), (80, 40), (139, 99)):
        assert grid.index(grid.world(*index)) == index
    assert not grid.contains(*grid.index(grid.world(-1, 0)))


def test_viewpoint_clearance_and_blocked_corridor():
    grid = area()
    grid.cells[:, 90:] = -1
    p = grid.world(89, 42)
    safe = reachable(grid, (-1., 0.))
    goal = viewpoint(p, grid, safe, grid)
    assert goal is not None and 0.14 < dist(p, goal) < 0.4
    grid.cells[:, 79] = 100
    safe = reachable(grid, (-1., 0.))
    assert not safe[42, 85]
    assert viewpoint(p, grid, safe, grid) is None
    assert reachable(grid, (4., 0.)) is None
    assert reachable(grid, p) is not None
    assert reachable(grid, grid.world(79, 42)) is None


def test_separation_reservations_and_waiting():
    grid = area()
    poses = {'a': (-1., 0.), 'b': (1., 0.)}
    costs = dict.fromkeys(poses, grid)
    history = History(poses, 3)
    busy = {'a': Target((-2., 0.), (-2., 0.))}
    options = build_candidates([(-2.1, 0.), (2., 0.)], grid, poses, costs, busy, history,
                               0., Settings(), None, {})
    assert set(options) == {'b'}
    assert [t.frontier for t in options['b']] == [(2., 0.)]
    assert options['b'][0].distance == dist(poses['b'], options['b'][0].point)


def test_failure_clusters_and_retry():
    h = History(['a', 'b'], 3)
    for i in range(3):
        h.record('a', (i * 0.1, 0), False, i * 20)
    assert len(h.failures) == 1
    assert h.blocked('b', (0, 0), 44)
    assert not h.blocked('b', (0, 0), 80)
    assert h.blocked('a', (0, 0), 80)
    for i in range(3):
        h.record('b', (0, 0), False, 100 + i * 20)
    assert all(h.blocked(n, (0, 0), 9999) for n in h.names)
    h.record('a', (3, 3), True, 200)
    assert h.blocked('a', (3, 3), 210)
    assert not h.blocked('a', (3, 3), 300)


def test_goal_and_simulation_timeout():
    target = Target((0., 1.), (0., 2.))
    goal = make_goal(target, Time(sec=5)).pose
    assert goal.header.frame_id == 'map' and goal.header.stamp.sec == 5
    assert goal.pose.orientation.z == pytest.approx(2**-0.5)
    assert goal.pose.orientation.w == pytest.approx(2**-0.5)
    job = Job(target, 0., 0., (0., 0.))
    assert not job.timeout((0., 0.), 6., Settings())
    assert not job.timeout((0., 0.2), 14., Settings())
    assert job.timeout((0., 0.2), 46., Settings()) == 'stuck'
    assert job.timeout((0., 1.), 60., Settings()) == 'timeout'


def test_pause_during_accept_and_late_result():
    job = Job(Target((0., 1.), (0., 2.)), 0., 0., (0., 0.))
    cancels = []
    handle = SimpleNamespace(accepted=True,
                             cancel_goal_async=lambda: cancels.append(1),
                             get_result_async=lambda: SimpleNamespace(add_done_callback=lambda cb: None))
    node = SimpleNamespace(jobs={'a': job}, get_logger=lambda: SimpleNamespace(info=lambda s: None),
                           seconds=lambda: 3., run=SimpleNamespace(task=lambda *args: None),
                           stats={'a': dict(sent=1, cancelled=0)})
    node.cancel = lambda n, j: Explorer.cancel(node, n, j)
    Explorer.pause(node)
    assert job.reason == 'paused' and not cancels
    Explorer.accept(node, 'a', job, SimpleNamespace(result=lambda: handle, exception=lambda: None))
    Explorer.pause(node)
    assert cancels == [1]
    Explorer.finish(node, 'a', job, False, 'cancelled')
    assert not node.jobs and node.stats['a']['cancelled'] == 1
    new = Job(job.target, 5., 5., (1., 0.))
    node.jobs['a'] = new
    Explorer.finish(node, 'a', job, True, 'late')
    assert node.jobs['a'] is new


def test_observation_needs_another_goal_after_success():
    from mse_exploration.check import progressed

    start = dict(known=10, robots={'a': dict(distance=0., succeeded=0)})
    row = dict(distance=1., succeeded=1, sent=2, last_success=2)
    data = dict(known=15, robots={'a': row})
    assert not progressed(start, data)
    row['sent'] = 3
    assert progressed(start, data)
    data['known'] = 10
    assert not progressed(start, data)


def test_long_detour_keeps_goal_as_remaining_path_decreases():
    job = Job(Target((4., 0.), (4.3, 0.)), 0., 0., (0., 0.))
    cfg = Settings()
    for t in range(0, 151, 5):
        job.feedback(48.7 - 0.2 * t, t)
        assert not job.timeout((0., 0.2 * t), t, cfg)
    assert job.last_gain == 150
    assert job.remaining == pytest.approx(18.7)


def test_stall_during_detour_and_replanning_jitter():
    cfg = Settings()
    job = Job(Target((4., 0.), (4.3, 0.)), 0., 0., (0., 0.))
    job.feedback(48.7, 0.)
    # 局部清图、重规划或空反馈不能无限推迟看门狗。
    for t, value in enumerate([48.4, 48.6, 50., 48.5, 0., np.nan, np.inf], start=1):
        job.feedback(value, t * 4.)
    assert job.last_gain == 0.
    assert job.timeout((0.01, 0.), 32., cfg) == 'stuck'
    assert job.timeout((1., 0.), 60., cfg) == 'timeout'


def test_no_frontier_message_and_progress_report(capsys):
    from mse_exploration.check import describe

    data = dict(known=251862, state='idle', frontiers=0, goals={},
                robots={'a': dict(distance=7., sent=1, failed=0, succeeded=1)})
    describe(data)
    assert '没有符合条件的探索前沿' in capsys.readouterr().out
    data.update(state='exploring', goals={'a': (2., 0.)},
                progress={'a': dict(reason='', remaining=12.4, since_move=6.0)})
    describe(data)
    report = capsys.readouterr().out
    assert '剩余路径 12.4 m' in report
    assert '有效位移 6.0 s' in report


def test_exterior_candidates_and_retreat_points():
    from mse_exploration.frontiers import in_bounds

    bounds = (-12.8, -12.4, 11.85, 12.7)
    for point in ((13.28, -4.38), (15.08, -1.98), (21.38, 8.78)):
        assert not in_bounds(point, bounds)
        assert in_bounds(point, None)
    grid = area()
    bounds = (-1., -1., 1., 1.)
    poses = {'a': (-0.8, 0.)}
    goals = build_candidates([(1.5, 0.), (0.8, 0.)], grid, poses, {'a': grid}, {},
                   History(poses, 3), 0., Settings(), bounds, {})
    assert goals['a'][0].frontier == (0.8, 0.)
    # 即使前沿在范围内，退到边界外的落点仍不能下发。
    safe = np.zeros_like(grid.cells, dtype=bool)
    safe[50, 92] = True
    assert viewpoint((0.9, 0.), grid, safe, grid) is not None
    assert viewpoint((0.9, 0.), grid, safe, grid, bounds=bounds) is None


def test_wait_reason_for_blocked_start_and_unreachable_frontier():
    grid = area()
    grid.cells[50, 70] = 99
    grid.cells[:, 80] = 100
    poses = {'a': grid.world(70, 50), 'b': (-1., 0.)}
    waiting = {}
    goals = build_candidates([(3., 0.)], grid, poses, dict.fromkeys(poses, grid), {},
                   History(poses, 3), 0., Settings(), None, waiting)
    assert goals == {'b': []}
    assert '不可通行' in waiting['a']
    assert '没有可达' in waiting['b']


def test_idle_robots_while_other_robots_work(capsys):
    from mse_exploration.check import describe

    row = dict(distance=75., sent=14, failed=0, succeeded=14)
    describe(dict(known=250673, state='exploring', frontiers=0,
                  goals={'b': (9.23, 6.28)}, robots={'a': row, 'b': row}))
    assert capsys.readouterr().out.count('暂无新前沿') == 1


def test_retry_lost_nav2_probe():
    from concurrent.futures import Future

    sent, removed = [], []
    clock = [0.]
    manager = SimpleNamespace(service_is_ready=lambda: True,
                              call_async=lambda _: sent.append(Future()) or sent[-1],
                              remove_pending_request=removed.append)
    poses = {'a': (0., 0.)}
    node = SimpleNamespace(seconds=lambda: clock[0], managers={'a': manager},
                           active=set(), probes={}, waiting={}, previous=poses,
                           map=area(), costs={'a': area()},
                           actions={'a': SimpleNamespace(server_is_ready=lambda: True)})
    assert not Explorer.ready(node, poses)
    assert 'Nav2' in node.waiting['a']
    clock[0] = 3.
    assert not Explorer.ready(node, poses)
    assert removed == [sent[0]]
    clock[0] = 4.
    assert not Explorer.ready(node, poses)
    assert len(sent) == 2
    sent[-1].set_result(SimpleNamespace(success=True))
    node.waiting.clear()
    assert Explorer.ready(node, poses)


def test_map_updates_do_not_override_student_points():
    from nav_msgs.msg import OccupancyGrid
    from visualization_msgs.msg import Marker

    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = 0.05
    grid.info.width = grid.info.height = 100
    grid.info.origin.orientation.w = 1.0
    cells = np.zeros((100, 100), dtype=np.int8)
    cells[:, 80:] = -1
    grid.data = cells.ravel().tolist()
    sent = []
    node = SimpleNamespace(bounds=None, jobs={}, cfg=Settings(), waiting={}, stats={}, names=[],
                           status=SimpleNamespace(publish=lambda _: None),
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
                               to_msg=lambda: Time(sec=2))),
                           markers=SimpleNamespace(publish=sent.append))
    node.completion = SimpleNamespace(remaining=None, reason='')
    node.run = SimpleNamespace(directory=None, saved=None, error='')
    node.metrics = lambda now: {}
    node.ended, node.minimum = None, .95
    node.save_error = ''
    node.stats = {'a': {'distance': 0.0}}
    node.frontiers = [(1., 1.)]
    Explorer.on_map(node, grid)
    Explorer.show(node, 'idle', 0.)
    assert node.frontiers and sent[-1].markers[0].points
    node.bounds = (0., 0., 3., 5.)
    Explorer.on_map(node, grid)
    Explorer.show(node, 'idle', 1.)
    assert node.frontiers == [(1., 1.)]
    node.frontiers = []
    Explorer.show(node, 'idle', 2.)
    assert node.known == 8000
    assert sent[-1].markers[0].action == Marker.DELETE
