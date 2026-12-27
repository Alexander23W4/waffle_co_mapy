"""平台的导航安全检查和候选构造。所有坐标均为 map 下的米。"""

from dataclasses import dataclass
from math import cos, dist, floor, sin
from typing import NamedTuple

import cv2
import numpy as np


@dataclass
class Grid:
    cells: np.ndarray
    resolution: float
    x: float
    y: float
    yaw: float = 0.0

    def world(self, col, row):
        dx, dy = (col + 0.5) * self.resolution, (row + 0.5) * self.resolution
        c, s = cos(self.yaw), sin(self.yaw)
        return self.x + dx * c - dy * s, self.y + dx * s + dy * c

    def index(self, point):
        dx, dy = point[0] - self.x, point[1] - self.y
        c, s = cos(self.yaw), sin(self.yaw)
        return floor((dx*c + dy*s) / self.resolution), floor((dy*c - dx*s) / self.resolution)

    def contains(self, col, row):
        h, w = self.cells.shape
        return 0 <= col < w and 0 <= row < h


def in_bounds(point, bounds):
    if bounds is None:
        return True
    x, y = point
    return bounds[0] <= x <= bounds[2] and bounds[1] <= y <= bounds[3]


def reachable(grid, position):
    """先标记与车体连通的低代价区域，再给目标点留出距未知区的余量。"""
    col, row = grid.index(position)
    walkable = ((grid.cells >= 0) & (grid.cells < 99)).astype('uint8')
    if not grid.contains(col, row) or not walkable[row, col]:
        return None
    cv2.floodFill(walkable, None, (col, row), 2, flags=4)
    area = (walkable == 2).astype('uint8')
    clearance = cv2.distanceTransform(area, cv2.DIST_L2, 5) * grid.resolution
    return (clearance >= 0.20) & (grid.cells <= 55)


def viewpoint(frontier, grid, safe, merged, max_retreat=2.0, bounds=None):
    """把前沿投到本车地图。退到可达的已知侧，排除隔墙的观察点。"""
    h, w = safe.shape
    u, v = grid.index(frontier)
    r = int(max_retreat / grid.resolution)
    x, y = max(0, u-r), max(0, v-r)
    if x >= w or y >= h or u+r < 0 or v+r < 0:
        return None
    rows, cols = np.nonzero(safe[y:v+r+1, x:u+r+1])
    rows, cols = rows + y, cols + x
    d2 = (rows-v)**2 + (cols-u)**2
    if not len(rows) or d2.min() > r*r:
        return None
    # 尝试几处邻近落点，避开两张地图尚未同步的栅格。
    for i in np.argsort(d2)[:24]:
        point = grid.world(int(cols[i]), int(rows[i]))
        if not in_bounds(point, bounds) or dist(point, frontier) > max_retreat:
            continue
        a, b = merged.index(point)
        if not merged.contains(a, b) or merged.cells[b, a] != 0:
            continue
        end_x, end_y = merged.index(frontier)
        n = max(abs(end_x-a), abs(end_y-b)) + 1
        line = merged.cells[np.rint(np.linspace(b, end_y, n)).astype(int),
                            np.rint(np.linspace(a, end_x, n)).astype(int)]
        if not np.any(line >= 50):
            return point
    return None


class Target(NamedTuple):
    point: tuple
    frontier: tuple
    distance: float = 0.0


@dataclass(frozen=True)
class Settings:
    goal_separation: float = 1.5
    goal_timeout: float = 60.0
    progress_timeout: float = 32.0
    progress_distance: float = 0.15
    failure_limit: int = 3


class History:
    """失败按区域、车辆累计。短时避开刚试过的位置，避免来回选中同一格。"""

    def __init__(self, names, limit):
        self.names = names
        self.limit = limit
        self.failures = {}
        self.recent = {}

    def record(self, name, point, success, now):
        self.recent = {p: t for p, t in self.recent.items() if t > now}
        self.recent[point] = now + (60 if success else 15)
        if not success:
            key = next((p for p in self.failures if dist(p, point) < 0.3), point)
            counts = self.failures.setdefault(key, dict.fromkeys(self.names, 0))
            counts[name] += 1

    def blocked(self, name, point, now):
        if any(t > now and dist(p, point) < 0.65 for p, t in self.recent.items()):
            return True
        return any(dist(p, point) < 0.5 and
                   (counts[name] >= self.limit or min(counts.values()) >= self.limit)
                   for p, counts in self.failures.items())


def conflicts(target, reserved, separation):
    return any(dist(target.point, t.point) < separation or
               dist(target.frontier, t.frontier) < separation for t in reserved)


def build_candidates(frontiers, merged, poses, costs, busy, history, now, cfg, bounds, waiting):
    """只给空闲车构造安全候选。保留原始目标供返回值校验。"""
    candidates = {}
    for name, grid in costs.items():
        if name in busy:
            continue
        pos = poses[name]
        safe = reachable(grid, pos)
        if safe is None:
            waiting[name] = '定位落在不可通行区域或地图之外，请核对雷达和地图是否对齐'
            continue
        options = candidates[name] = []
        if frontiers:
            waiting[name] = '没有可达的前沿观察点'
        for p in frontiers:
            if not in_bounds(p, bounds) or not merged.contains(*merged.index(p)):
                continue
            goal = viewpoint(p, grid, safe, merged, bounds=bounds)
            if goal is None:
                continue
            waiting[name] = '可达目标过近、已被占用或处于冷却期'
            distance = dist(pos, goal)
            if distance < 0.7 or history.blocked(name, goal, now):
                continue
            if any(dist(goal, q) < 0.8 for other, q in poses.items() if other != name):
                continue
            target = Target(goal, p, distance)
            if not conflicts(target, busy.values(), cfg.goal_separation):
                options.append(target)
        if options:
            waiting[name] = '本轮算法未给该车分配目标'
    return candidates
