"""测试平台的输入输出边界和判定规则，学生可以自由更换两段算法。"""

from types import SimpleNamespace

import numpy as np
import pytest

from mse_exploration import student_algorithm as student
from mse_exploration.experiment import Completion, evaluate
from mse_exploration.frontiers import Grid, History, Settings, Target
from mse_exploration.goal_assigner import Explorer
from mse_exploration.strategy import checked_points, checked_selection, decide


NAMES = ('robot_0', 'robot_1', 'robot_2')
BOUNDS = (-4., -4., 4., 4.)


def grid():
    return Grid(np.zeros((80, 80), dtype=np.int8), .1, -4., -4.)


def test_malformed_and_duplicate_candidates():
    area = grid()
    area.cells[40, 40] = 100
    warnings = []
    points = [(0., 0.), (-7., 0.), (1, np.nan), [np.inf, 1], '45', None, (0, 1, 2),
              (True, 2), (4., 0.), np.array([1., 1.]), (1, 1)]
    assert checked_points(points, area, BOUNDS, warnings.append) == [(1., 1.)]
    assert len(warnings) == 9
    with pytest.raises(ValueError, match='find_points'):
        checked_points(None, area, BOUNDS, warnings.append)


def test_invalid_selections_and_reservations():
    a = Target((2., 0.), (2., .2))
    b = Target((2., 1.), (2., 1.2))
    c = Target((-1., 0.), (-1., .2))
    warnings = []
    options = {'a': [a], 'b': [b]}
    choose = lambda raw: checked_selection(raw, options, {'c': c}, 1.5, warnings.append)
    assert choose({'a': a, 'b': b, 'c': c, 'bad': a}) == {'a': a}
    assert choose({'a': b, 'b': Target(*b)}) == {}
    assert len(warnings) == 5
    assert not checked_selection({'a': a}, options, {'c': b}, 1.5, warnings.append)
    with pytest.raises(ValueError, match='select_points'):
        choose([a])


def test_student_receives_copies_and_cannot_inject_targets(monkeypatch):
    area = grid()
    poses = {'a': (0., 0.), 'b': (0., -2.)}
    stats = {'a': {'distance': 12.5}, 'b': {'distance': 9.}}
    busy = {'b': Target((0., 2.), (0., 2.))}
    warnings = []

    def find(view, robots, bounds):
        assert not view.cells.flags.writeable and robots['b']['busy']
        robots['a']['distance'] = 999.
        view.cells.flags.writeable = True
        view.cells[:] = 100
        return [(2., 0.)]

    def select(view, robots, candidates, current):
        assert robots['a'] == dict(distance=12.5, busy=False, position=(0., 0.))
        assert not view.cells.any() and list(candidates) == ['a']
        current.clear()
        candidates['a'].append(Target((100., 100.), (5., 5.)))
        return {'a': candidates['a'][-1]}

    monkeypatch.setattr(student, 'find_points', find)
    monkeypatch.setattr(student, 'select_points', select)
    points, selected = decide(area, poses, stats, {'a': area}, busy, History(poses, 3),
                              0., Settings(), BOUNDS, {}, warnings.append)
    assert points == [(2., 0.)] and not selected
    assert len(warnings) == 1 and '原始目标' in warnings[0]
    assert not area.cells.any() and stats['a']['distance'] == 12.5 and 'b' in busy


def fake_node():
    area = grid()
    poses = dict(zip(NAMES, ((0., 0.), (-1., -1.), (1., 1.))))
    stats = {n: dict(succeeded=1, distance=i+1.) for i, n in enumerate(NAMES)}
    log = SimpleNamespace(info=lambda msg: None, warn=lambda msg: None)
    return SimpleNamespace(
        now=0., ended=None, enabled=True, names=NAMES, jobs={}, map=area, bounds=BOUNDS,
        fraction=0.99, minimum=.95, limit=1200., stats=stats, warnings=[],
        cfg=Settings(), costs=dict.fromkeys(NAMES, area), history=History(NAMES, 3),
        ready_after=dict.fromkeys(NAMES, 0.), completion=Completion(15.),
        positions=lambda: poses, ready=lambda _: True, count_publishers=lambda _: 1,
        run=SimpleNamespace(started=None, sample=lambda *args: None), saved=[],
        get_logger=lambda: log, show=lambda *args: None, metrics=lambda now: {},
        pause=lambda *args: None, frontiers=[])


def tick(node, now):
    node.seconds = lambda: now
    node.motion = dict.fromkeys(NAMES, (now, True))
    node.save = node.saved.append
    node.algorithm_warning = node.warnings.append
    Explorer.tick(node)


@pytest.mark.parametrize('fraction, expected', [(.949999, None), (.95, 3.), (.99, 3.), (None, None)])
def test_finish_is_independent_of_coverage_and_frontiers(monkeypatch, fraction, expected):
    monkeypatch.setattr(student, 'find_points', lambda *args: [(2., 0.)])
    monkeypatch.setattr(student, 'select_points', lambda *args: {})
    node = fake_node()
    for row in node.stats.values():
        row['succeeded'] = 0
    for t in range(15):
        node.fraction = t / 20.
        tick(node, t)
        assert not node.saved
    node.fraction = fraction
    tick(node, 15.)
    assert node.frontiers and node.saved == ['finished'] and node.ended == 15.
    result = evaluate(node.state, node.stats, node.fraction, node.minimum)
    assert result['completed'] and result['max_distance'] == 3.
    assert result['qualified'] == (expected is not None)
    assert result['score'] == expected
    tick(node, 1201.)
    assert node.saved == ['finished']


def test_goal_before_deadline_restarts_countdown(monkeypatch):
    monkeypatch.setattr(student, 'find_points', lambda *args: [(2., 0.)])
    node = fake_node()
    name = NAMES[0]
    def choose(grid, robots, candidates, busy):
        return {name: candidates[name][0]} if node.seconds() == 15. else {}
    def send(n, t, p, now):
        node.jobs[n] = SimpleNamespace(target=t, reason='', timeout=lambda *args: '')
    monkeypatch.setattr(student, 'select_points', choose)
    node.previous = node.positions()
    node.send = send
    for t in range(18):
        tick(node, t)
    assert node.jobs and node.state == 'exploring' and not node.saved
    node.jobs.clear()
    for t in range(18, 33):
        tick(node, t)
        assert not node.saved
    tick(node, 33.)
    assert node.saved == ['finished']


def test_brief_motion_between_ticks_resets_idle_window(monkeypatch):
    from nav_msgs.msg import Odometry
    monkeypatch.setattr(student, 'find_points', lambda *args: [])
    monkeypatch.setattr(student, 'select_points', lambda *args: {})
    node = fake_node()
    node.previous = {}
    for t in range(15):
        tick(node, t)
    msg = Odometry()
    msg.header.stamp.sec = 14
    msg.header.stamp.nanosec = 200000000
    msg.twist.twist.angular.z = .2
    Explorer.on_odom(node, NAMES[0], msg)
    tick(node, 15.)
    assert not node.saved and node.completion.remaining == 15.


def test_bad_algorithm_has_deadline_and_no_grade(monkeypatch):
    def fail(*args):
        raise RuntimeError('算法异常')
    monkeypatch.setattr(student, 'find_points', fail)
    node = fake_node()
    tick(node, 8.)
    assert '算法异常' in node.warnings[0] and not node.jobs
    tick(node, 1207.)
    assert not node.saved
    tick(node, 1208.)
    assert node.saved == ['timed_out'] and not node.enabled
    assert evaluate(node.state, node.stats, node.fraction, node.minimum)['score'] is None


def test_maximum_distance_only_for_complete_three_robot_trial():
    rows = {n: dict(distance=d) for n, d in zip(NAMES, (63.54, 99.27156, 61.5))}
    result = evaluate('finished', rows, .95, .95)
    assert result['score'] == result['max_distance'] == 99.27156
    assert result['mean_distance'] == pytest.approx(224.31156 / 3)
    for kind in ('snapshot', 'interrupted', 'timed_out', 'exploring'):
        assert evaluate(kind, rows, .95, .95)['score'] is None
    del rows['robot_0']
    assert evaluate('finished', rows, .95, .95)['score'] is None
