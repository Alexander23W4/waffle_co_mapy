import csv
import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from mse_exploration.check import describe
from mse_exploration.experiment import Completion, Experiment, coverage
from mse_exploration.frontiers import Grid, Target
from mse_exploration.goal_assigner import Job


def test_fixed_coverage_unknown_unseen_and_exterior():
    bounds = (-1., -1., 1., 1.)
    grid = Grid(np.full((2, 4), 100, dtype=np.int8), 0.5, -1., -1.)
    assert coverage(grid, bounds) == 0.5
    grid.cells[1, 0] = -1
    assert coverage(grid, bounds) == 7 / 16
    grid.cells = np.pad(grid.cells, ((0, 0), (0, 100)), constant_values=0)
    assert coverage(grid, bounds) == 7 / 16
    grid.x = -60.
    assert coverage(grid, bounds) == 0.
    assert coverage(grid, None) is None


@pytest.mark.parametrize('state, stopped', [
    ('paused', True), ('waiting', True), ('exploring', True), ('idle', False),
])
def test_observation_restarts_on_interruption(state, stopped):
    rule = Completion(15.)
    for t in range(15):
        assert not rule.update(t, 'idle', True)
    assert not rule.update(15., state, stopped)
    assert rule.remaining is None
    for t in range(16, 31):
        assert not rule.update(t, 'idle', True)
    assert rule.update(31., 'idle', True)
    assert rule.remaining == 0.


def test_gap_and_clock_reset():
    rule = Completion(2.)
    for t in (0., 1., 7., 0., 1.):
        assert not rule.update(t, 'idle', True)
    assert rule.update(2., 'idle', True)
    for invalid in (0., -1., np.nan):
        with pytest.raises(ValueError):
            Completion(invalid)


def test_csv_and_navigation_map(tmp_path):
    log = SimpleNamespace(info=lambda msg: None)
    run = Experiment(tmp_path, ['a'], [(1., 0., 0.)], {'min_coverage': .95}, log)
    grid = Grid(np.array([[0, -1], [100, 0]], dtype=np.int8), 0.05, -1., 2.)
    stats = {'a': dict(distance=1.5, sent=1, succeeded=1, failed=0, cancelled=0)}
    metrics = dict(state='finished', elapsed_s=3., coverage=0.75, known_m2=0.0075,
                   frontiers=0)
    run.sample(5., 'finished', {'a': (-0.975, 2.025)}, stats, {}, {}, metrics)
    job = Job(Target((-1., 2.), (-1., 3.)), 2., 2., (0., 0.))
    run.task('a', 1, job, 5., 'succeeded', '4')
    one = run.save('snapshot', grid, metrics, stats, {})
    two = run.save('finished', grid, metrics, stats, {})
    run.close()
    assert one != two
    assert json.loads((one / 'summary.json').read_text())['kind'] == 'snapshot'
    assert json.loads((two / 'summary.json').read_text())['totals']['distance'] == 1.5
    meta = yaml.safe_load((two / 'map.yaml').read_text())
    assert meta['origin'] == [-1., 2., 0.] and meta['resolution'] == 0.05
    assert cv2.imread(str(two / meta['image']), 0).tolist() == [[0, 254], [254, 205]]
    assert (two / 'tracks.png').exists()
    with (run.directory / 'tasks.csv').open() as stream:
        assert next(csv.DictReader(stream))['duration_s'] == '3.0'
    with (run.directory / 'progress.csv').open() as stream:
        row = next(csv.DictReader(stream))
        assert row['robot'] == 'a' and row['coverage'] == '0.75'
    with pytest.raises(ValueError):
        run.save('snapshot', None, metrics, stats, {})


def test_unwritable_recording_does_not_stop_sampling(tmp_path):
    log = SimpleNamespace(error=lambda msg: None)
    taken = tmp_path / 'taken'
    taken.write_text('existing')
    run = Experiment(taken, ['a'], [(0., 1., 0.)], {}, log)
    run.sample(5., 'exploring', {'a': (1., 2.)}, {'a': {}}, {}, {}, {})
    assert run.error and run.tracks['a'] == [(1., 2.)]
    assert taken.read_text() == 'existing'


def test_display_countdown_and_finish(capsys):
    data = dict(state='idle', known=100, robots={}, goals={}, frontiers=0, elapsed_s=7.,
                coverage=.98, known_m2=.25, finish_remaining=3.)
    describe(data)
    text = capsys.readouterr().out
    assert '98.00%' in text and '剩余 3.0 仿真秒' in text
    data.update(state='finished', last_saved='/tmp/example')
    describe(data)
    text = capsys.readouterr().out
    assert '/tmp/example' in text and '已达到探索结束条件' in text


@pytest.mark.parametrize('fraction, expected_score', [(.949999, None), (.95, 22.5)])
def test_saved_finished_result_preserves_distance_even_below_threshold(
        tmp_path, fraction, expected_score):
    messages = []
    stats = {f'robot_{i}': dict(distance=d, sent=1, succeeded=1, failed=0, cancelled=0)
             for i, d in enumerate([12.5, 22.5, 10.0])}
    run = Experiment(tmp_path, list(stats), [(1., 0., 0.)] * 3, {'min_coverage': .95},
                     SimpleNamespace(info=messages.append))
    grid = Grid(np.zeros((4, 4), dtype=np.int8), .05, 0., 0.)
    metrics = dict(state='finished', coverage=fraction, elapsed_s=30., frontiers=2)
    folder = run.save('finished', grid, metrics, stats, {})
    run.close()
    report = json.loads((folder / 'summary.json').read_text())
    assert report['coverage'] == fraction and report['state'] == 'finished'
    assert report['evaluation']['max_distance'] == 22.5
    assert report['evaluation']['score'] == expected_score
    assert report['evaluation']['qualified'] == (expected_score is not None)
    assert '最大行驶距离 22.50 m' in messages[-1]
    assert ('未达标' in messages[-1]) == (expected_score is None)
