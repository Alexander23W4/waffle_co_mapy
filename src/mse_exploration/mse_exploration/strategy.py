"""学生函数与 ROS 节点之间的数据转换和校验。"""

from dataclasses import replace
from math import isfinite
from numbers import Real

import numpy as np

from . import student_algorithm
from .frontiers import build_candidates, conflicts, in_bounds


def checked_points(raw, grid, bounds, warn):
    if not isinstance(raw, (list, tuple, np.ndarray)):
        raise ValueError('find_points 应返回 [(x, y), ...]')
    points = []
    seen = set()
    for i, p in enumerate(raw):
        if (not isinstance(p, (list, tuple, np.ndarray)) or np.ndim(p) != 1 or len(p) != 2
                or not all(isinstance(x, Real) and not isinstance(x, bool) and isfinite(x) for x in p)):
            warn(f'find_points 第 {i + 1} 个点应为两个有限数值')
            continue
        point = tuple(map(float, p))
        if not in_bounds(point, bounds):
            warn(f'候选点 {point} 超出任务边界')
            continue
        col, row = grid.index(point)
        if not grid.contains(col, row) or grid.cells[row, col] >= 50:
            warn(f'候选点 {point} 位于地图外或障碍物内')
            continue
        if point not in seen:
            seen.add(point)
            points.append(point)
    return points


def checked_selection(raw, candidates, busy, separation, warn):
    if not isinstance(raw, dict):
        raise ValueError('select_points 应返回 {机器人名称: 候选目标对象}')
    selected = {}
    reserved = list(busy.values())
    for name, target in raw.items():
        if name not in candidates:
            warn(f'{name} 不存在、正在执行任务或暂不可用')
        elif not any(target is option for option in candidates[name]):
            warn(f'{name} 必须返回本车 candidates 中的原始目标对象')
        elif conflicts(target, reserved, separation):
            warn(f'{name} 的目标与其他车冲突，目标间距至少为 {separation} 米')
        else:
            selected[name] = target
            reserved.append(target)
    return selected


def decide(grid, poses, stats, available, busy, history, now, cfg, bounds, waiting, warn):
    """学生只接收地图副本、状态快照和不可变目标，调度器保留原始数据。"""
    def robots():
        return {n: dict(position=p, distance=stats[n]['distance'], busy=n in busy)
                for n, p in poses.items()}

    def snapshot():
        view = replace(grid, cells=grid.cells.copy())
        view.cells.flags.writeable = False
        return view

    points = []
    function = 'find_points'
    try:
        raw = student_algorithm.find_points(snapshot(), robots(), bounds)
        points = checked_points(raw, grid, bounds, warn)
        candidates = build_candidates(points, grid, poses, available, busy, history, now,
                                      cfg, bounds, waiting)
        function = 'select_points'
        options = {name: list(items) for name, items in candidates.items()}
        raw = student_algorithm.select_points(snapshot(), robots(), options, dict(busy))
        selected = checked_selection(raw, candidates, busy, cfg.goal_separation, warn)
    except Exception as exc:
        warn(f'{function} 调用失败，{type(exc).__name__} {exc}')
        # 异常中断的决策不等于主动返回空目标。
        return points, None
    for name in selected:
        waiting.pop(name, None)
    return points, selected
