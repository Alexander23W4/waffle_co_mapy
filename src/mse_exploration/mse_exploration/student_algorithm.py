"""作业提交文件。只修改本文件，保留两个函数的名称、参数和返回格式。

坐标为 map 坐标系下的 (x, y)，单位米。两个函数均可使用 robots 中的
position、distance（累计里程）和 busy。可以自行增加辅助函数、类及常量。
"""

from heapq import heappop, heappush
from itertools import combinations, product
from math import dist, sqrt

import cv2
import numpy as np


def coverage_is_sufficient(grid, bounds):
    """在任务范围内保留 1.5 个百分点的覆盖率余量。"""
    if bounds is None or abs(grid.yaw) > 1e-6:
        return False
    left, bottom, right, top = bounds
    resolution = grid.resolution
    width = max(1, round((right - left) / resolution))
    height = max(1, round((top - bottom) / resolution))
    x = round((left - grid.x) / resolution)
    y = round((bottom - grid.y) / resolution)
    cells = grid.cells[max(0, y):max(0, y + height), max(0, x):max(0, x + width)]
    return np.count_nonzero(cells >= 0) >= 0.965 * width * height


def find_points(grid, robots, bounds):
    """返回候选探索点列表 [(x, y), ...]。bounds 为 (xmin, ymin, xmax, ymax)。

    grid.cells[row, col] 中 -1 为未知，0 为空闲，100 为占用。
    grid.world(col, row) 和 grid.index((x, y)) 用于栅格与地图坐标互转。
    """
    if coverage_is_sufficient(grid, bounds):
        return []
    cells = grid.cells
    res = grid.resolution  # 米/格

    def disk(metres):
        side = 2 * round(metres / res) + 1
        return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (side, side))

    # 找出靠近未知区域的空闲格。忽略细小空隙和紧贴墙面的点。
    unknown = cv2.morphologyEx((cells < 0).astype('uint8'), cv2.MORPH_OPEN, disk(0.15))
    near_unknown = cv2.dilate(unknown, np.ones((3, 3), np.uint8))
    near_wall = cv2.dilate((cells >= 50).astype('uint8'), disk(0.30))
    edge = ((cells == 0) & (near_unknown > 0) & (near_wall == 0)).astype('uint8')

    # 长边界的两端可能通向不同走廊。每段保留中心和相距足够远的观测点。
    count, labels, _, centers = cv2.connectedComponentsWithStats(cv2.dilate(edge, disk(0.05)))
    component_points = []
    min_spacing = (1.8 / res) ** 2
    for label in range(1, count):
        rows, cols = np.nonzero((labels == label) & (edge > 0))
        if len(rows) * res < 0.35:
            continue
        cx, cy = centers[label]
        index = int(np.argmin((cols - cx)**2 + (rows - cy)**2))
        spacing = np.full(rows.shape, np.inf)
        points = []
        for _ in range(4):
            point = grid.world(int(cols[index]), int(rows[index]))
            if (bounds is None or
                    bounds[0] <= point[0] <= bounds[2] and bounds[1] <= point[1] <= bounds[3]):
                points.append(point)
            spacing = np.minimum(spacing, (cols - cols[index])**2 + (rows - rows[index])**2)
            index = int(np.argmax(spacing))
            if spacing[index] < min_spacing:
                break
        if points:
            component_points.append((len(rows), points))

    # 给不同的边界各留一个候选，再补较长边界的备选落点。
    component_points.sort(key=lambda item: item[0], reverse=True)
    return [points[i] for i in range(4) for _, points in component_points if i < len(points)][:36]


def planning_grid(grid):
    """把已观测地图聚合为约 25 cm 的栅格，保留细墙。"""
    stride = max(1, round(0.25 / grid.resolution))
    rows, cols = grid.cells.shape
    padded = np.pad(grid.cells, ((0, -rows % stride), (0, -cols % stride)),
                    constant_values=-1)
    blocks = padded.reshape(padded.shape[0] // stride, stride,
                            padded.shape[1] // stride, stride)
    walls = np.any(blocks >= 50, axis=(1, 3))
    free = ~walls & (np.mean(blocks == 0, axis=(1, 3)) >= 0.25)
    unknown = ~walls & (np.mean(blocks < 0, axis=(1, 3)) >= 0.5)
    return stride, walls, free, unknown


def route_distances(walkable, origin, destinations):
    """用一次有界搜索估计各落点的绕墙距离，单位为粗栅格。"""
    rows, cols = walkable.shape

    def inside(x, y):
        return 0 <= x < cols and 0 <= y < rows

    if not inside(*origin):
        return {}
    remaining = {point for point in destinations if inside(*point)}
    reached = {}
    costs = {origin: 0.0}
    queue = [(0.0, *origin)]
    straight = ((1, 0), (-1, 0), (0, 1), (0, -1))
    diagonal = ((1, 1), (-1, 1), (1, -1), (-1, -1))
    while queue and remaining:
        cost, x, y = heappop(queue)
        if cost != costs[x, y]:
            continue
        if (x, y) in remaining:
            reached[x, y] = cost
            remaining.remove((x, y))
        for dx, dy in straight + diagonal:
            nx, ny = x + dx, y + dy
            if not inside(nx, ny) or not walkable[ny, nx]:
                continue
            if dx and dy and not (walkable[y, nx] and walkable[ny, x]):
                continue
            next_cost = cost + (sqrt(2) if dx and dy else 1.0)
            if next_cost < costs.get((nx, ny), float('inf')):
                costs[nx, ny] = next_cost
                heappush(queue, (next_cost, nx, ny))
    return reached


def visible_unknown(origin, walls, unknown, offsets, unknown_limit):
    """估计候选落点能看到的未知栅格。墙面挡住视线，未知深处限制探测距离。"""
    rows, cols = unknown.shape
    x = origin[0] + offsets[0]
    y = origin[1] + offsets[1]
    inside = (x >= 0) & (x < cols) & (y >= 0) & (y < rows)
    xc = np.clip(x, 0, cols - 1)
    yc = np.clip(y, 0, rows - 1)
    unseen = unknown[yc, xc]
    clear = np.logical_and.accumulate(inside & ~walls[yc, xc], axis=1)
    near = np.cumsum(unseen, axis=1) <= unknown_limit
    mask = np.zeros(unknown.size, dtype=np.uint8)
    mask[(yc * cols + xc)[clear & near & unseen]] = 1
    return int.from_bytes(np.packbits(mask, bitorder='little').tobytes(), 'little')


def select_points(grid, robots, candidates, busy):
    """联合选择预计新增覆盖互补、路径较短的原始候选对象。"""
    names = [name for name, targets in candidates.items() if targets]
    if not names:
        return {}
    stride, walls, free, unknown = planning_grid(grid)
    cell_size = stride * grid.resolution
    angles = np.linspace(0, 2 * np.pi, 72, endpoint=False)[:, None]
    steps = np.arange(1, max(2, round(9.0 / cell_size)) + 1)
    offsets = tuple(np.rint(axis(angles) * steps).astype(int) for axis in (np.cos, np.sin))

    def cell(point):
        col, row = grid.index(point)
        return col // stride, row // stride

    views = {}

    def view(point):
        if point not in views:
            views[point] = visible_unknown(point, walls, unknown, offsets,
                                           max(1, round(4.0 / cell_size)))
        return views[point]

    reserved = 0
    for target in busy.values():
        reserved |= view(cell(target.point))

    options = []
    for name in names:
        nearby = sorted(candidates[name], key=lambda target: target.distance)[:18]
        points = [cell(target.point) for target in nearby]
        paths = route_distances(free, cell(robots[name]['position']), points)
        travelled = robots[name]['distance']
        ranked = []
        for target, point in zip(nearby, points):
            path = paths.get(point)
            cost = (2.4 * target.distance if path is None
                    else max(target.distance, path * cell_size))
            fresh = view(point) & ~reserved
            gain = fresh.bit_count()
            # 大片未知区能消除更多后续目标，同时给低里程车辆留出接力机会。
            utility = (gain + 2) ** 0.68 / (1.5 + cost + 0.25 * travelled) ** 0.85
            ranked.append((target, fresh, gain, utility))
        ranked.sort(key=lambda item: item[3], reverse=True)
        options.append([None, *ranked[:5]])

    best_score = 0.0
    best = {}
    for assignment in product(*options):
        selected = [(name, item) for name, item in zip(names, assignment) if item is not None]
        targets = [item[0] for _, item in selected]
        if any(dist(a.point, b.point) < 1.5 or dist(a.frontier, b.frontier) < 1.5
               for a, b in combinations(targets, 2)):
            continue
        union = 0
        total_gain = score = 0.0
        for _, (_, fresh, gain, utility) in selected:
            union |= fresh
            total_gain += gain
            score += utility
        # 同一未知区可被多车同时看见。奖励新增覆盖，压低重复探索的组合。
        score *= ((union.bit_count() + 2) / (total_gain + 2)) ** 0.8
        if score > best_score:
            best_score = score
            best = dict(zip((name for name, _ in selected), targets))
    return best
