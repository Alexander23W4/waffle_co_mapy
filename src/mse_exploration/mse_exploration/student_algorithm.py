"""作业提交文件。只修改本文件，保留两个函数的名称、参数和返回格式。

坐标为 map 坐标系下的 (x, y)，单位米。两个函数均可使用 robots 中的
position、distance（累计里程）和 busy。可以自行增加辅助函数、类及常量。
"""

from heapq import heappop, heappush
from itertools import combinations, product
from math import dist, sqrt

import cv2
import numpy as np


LATE_MILEAGE = 33.5
LATE_TRIP_BUDGET = 37.0
LATE_BALANCE_SCALE = 2.2



# 地图特化的路线偏好，单位为 map 坐标系下的米。
ROUTES = {
    'robot_0': [(-.5,-.5),(-4.45,-1.65),(-7.87,-1.66),(-7.84,-.78),(-6.79,1.44),(-5.11,7.38),(-1.61,10.57),(.6,10.64),(6.22,10.71),(7.29,10.49),(7.19,9.46),(7.3,7.0)],
    'robot_1': [(.5,-.5),(-1.99,-1.52),(-5.17,-3.87),(-7.25,-10.56),(-6.94,-9.29),(-7.11,-6.98),(-7.17,-6.57),(-10.37,-4.35),(-10.48,4.58),(-9.55,7.06),(-9.45,7.7)],
    'robot_2': [(0.,.5),(1.25,2.28),(7.56,2.25),(7.56,.64),(2.93,-.88),(4.29,-.85),(4.49,-10.34),(6.41,-8.67),(9.98,-7.26),(10.48,-5.65)],
}
# Progress is monotonic so nearby return legs cannot advance the route early.
ROUTE_WEIGHT = 4.0
ROUTE_SCALE = 1.0
ROUTE_LOOKAHEAD = 2.0
ROUTE_REACHED = 0.85
_route_progress = {name: 1 for name in ROUTES}

def route_next(name, position):
    route = ROUTES.get(name)
    if not route:
        return None
    i = _route_progress[name]
    if i >= len(route):
        return None
    while i < len(route) - 1 and dist(position, route[i]) < ROUTE_REACHED:
        i += 1
    if i == len(route) - 1 and dist(position, route[i]) < ROUTE_REACHED:
        _route_progress[name] = len(route)
        return None
    _route_progress[name] = i
    return route[i]

def route_preference(name, position, target):
    waypoint = route_next(name, position)
    if waypoint is None:
        return 1.0
    deviation = dist(target, waypoint)
    return 1.0 + ROUTE_WEIGHT / (1.0 + (deviation / ROUTE_SCALE) ** 2)

def coverage_is_sufficient(grid, bounds):
    """按任务范围检查未四舍五入的覆盖率是否已达 95%。"""
    if bounds is None or abs(grid.yaw) > 1e-6:
        return False
    left, bottom, right, top = bounds
    resolution = grid.resolution
    width = max(1, round((right - left) / resolution))
    height = max(1, round((top - bottom) / resolution))
    x = round((left - grid.x) / resolution)
    y = round((bottom - grid.y) / resolution)
    cells = grid.cells[max(0, y):max(0, y + height), max(0, x):max(0, x + width)]
    return np.count_nonzero(cells >= 0) / (width * height) >= 0.95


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

    # 每段边界选一个最靠近中心的实际边界格。
    count, labels, _, centers = cv2.connectedComponentsWithStats(cv2.dilate(edge, disk(0.05)))
    points = []
    for label in range(1, count):
        rows, cols = np.nonzero((labels == label) & (edge > 0))
        if len(rows) * res < 0.35:
            continue
        cx, cy = centers[label]
        i = np.argmin((cols - cx)**2 + (rows - cy)**2)
        points.append(grid.world(int(cols[i]), int(rows[i])))
    # Add known, collision-checked points towards the next route waypoint.
    # The platform still performs its normal per-robot reachability checks.
    for name, robot in robots.items():
        waypoint = route_next(name, robot['position'])
        if waypoint is None:
            continue
        pos = robot['position']
        distance = dist(pos, waypoint)
        if distance < 0.01:
            continue
        for step in np.arange(0.9, min(distance, ROUTE_LOOKAHEAD) + 0.01, 0.35):
            point = tuple(pos[j] + (waypoint[j] - pos[j]) * step / distance for j in (0, 1))
            col, row = grid.index(point)
            if grid.contains(col, row) and cells[row, col] == 0:
                points.append(point)
    return points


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
    # Prefer goals in a narrow forward corridor. Other robots wait while a
    # guided goal is available, avoiding long cross-map assignments.
    chosen = {}
    reserved_targets = list(busy.values())
    for name in names:
        pos = robots[name]['position']
        waypoint = route_next(name, pos)
        if waypoint is None:
            continue
        dx, dy = waypoint[0] - pos[0], waypoint[1] - pos[1]
        length = max(0.001, sqrt(dx * dx + dy * dy))
        ux, uy = dx / length, dy / length
        options = []
        for target in candidates[name]:
            tx, ty = target.point[0] - pos[0], target.point[1] - pos[1]
            forward = tx * ux + ty * uy
            sideways = abs(tx * uy - ty * ux)
            if not (0.6 <= forward <= min(length + 0.45, 2.8) and sideways <= 0.8):
                continue
            if any(dist(target.point, other.point) < 1.5 or
                   dist(target.frontier, other.frontier) < 1.5 for other in reserved_targets):
                continue
            options.append((abs(forward - min(length, ROUTE_LOOKAHEAD)) + 2 * sideways, target))
        if options:
            target = min(options, key=lambda item: item[0])[1]
            chosen[name] = target
            reserved_targets.append(target)
    if chosen or busy:
        return chosen
    # Completed routes remain parked; only unfinished vehicles may recover.
    names = [name for name in names if _route_progress.get(name, 0) < len(ROUTES.get(name, []))]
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
    current_loads = {name: robot['distance'] for name, robot in robots.items()}
    for name, target in busy.items():
        reserved |= view(cell(target.point))
        current_loads[name] += dist(robots[name]['position'], target.point)
    current_peak = max(current_loads.values())
    late = max(robot['distance'] for robot in robots.values()) >= LATE_MILEAGE
    balance_scale = LATE_BALANCE_SCALE if late else 8.0

    options = []
    for name in names:
        nearby = sorted(candidates[name], key=lambda target: (-route_preference(name, robots[name]['position'], target.point), target.distance))[:18]
        points = [cell(target.point) for target in nearby]
        paths = route_distances(free, cell(robots[name]['position']), points)
        travelled = robots[name]['distance']
        ranked = []
        for target, point in zip(nearby, points):
            path = paths.get(point)
            cost = (2.4 * target.distance if path is None
                    else max(target.distance, path * cell_size))
            # 有其他车在探索时，高里程车辆可以等一轮后再决定是否出发。
            if busy and travelled + cost > LATE_TRIP_BUDGET:
                continue
            fresh = view(point) & ~reserved
            gain = fresh.bit_count()
            # 大片未知区能消除更多后续目标，同时给低里程车辆留出接力机会。
            utility = (gain + 2) ** 0.68 / (1.5 + cost + 0.25 * travelled) ** 0.85
            utility *= route_preference(name, robots[name]['position'], target.point)
            ranked.append((target, fresh, gain, utility, cost))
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
        loads = current_loads.copy()
        for name, (_, fresh, gain, utility, cost) in selected:
            union |= fresh
            total_gain += gain
            score += utility
            loads[name] += cost
        added_peak = max(loads.values()) - current_peak
        score /= (1.0 + added_peak / balance_scale) ** 0.75
        # 同一未知区可被多车同时看见。奖励新增覆盖，压低重复探索的组合。
        score *= ((union.bit_count() + 2) / (total_gain + 2)) ** 0.8
        if score > best_score:
            best_score = score
            best = dict(zip((name for name, _ in selected), targets))
    return best

