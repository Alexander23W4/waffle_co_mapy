"""作业提交文件。只修改本文件，保留两个函数的名称、参数和返回格式。

坐标为 map 坐标系下的 (x, y)，单位米。两个函数均可使用 robots 中的
position、distance（累计里程）和 busy。可以自行增加辅助函数、类及常量。
"""

from itertools import combinations, product
from math import dist

import cv2
import numpy as np


def find_points(grid, robots, bounds):
    """返回候选探索点列表 [(x, y), ...]。bounds 为 (xmin, ymin, xmax, ymax)。

    grid.cells[row, col] 中 -1 为未知，0 为空闲，100 为占用。
    grid.world(col, row) 和 grid.index((x, y)) 用于栅格与地图坐标互转。
    """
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
    return points


def select_points(grid, robots, candidates, busy):
    """返回 {机器人名称: 该车候选列表中的目标对象}，可以只给部分空闲车分配。

    candidates[name] 是平台筛选后的目标列表。target.frontier 为探索点，
    target.point 为实际导航落点，target.distance 为本车到落点的直线距离。
    busy 是正在执行的 {机器人名称: 目标对象}。robots[name]['distance'] 为累计里程。
    """
    # 每台车最多取八个近候选。三台车含空选项，最多检查 9³ 种组合。
    names = [name for name, targets in candidates.items() if targets]
    options = [
        [None, *sorted(candidates[name], key=lambda target: target.distance)[:8]]
        for name in names
    ]
    projected = {name: robot['distance'] for name, robot in robots.items()}
    for name, target in busy.items():
        projected[name] += dist(robots[name]['position'], target.point)

    best_key = None
    best_selection = {}
    for assignment in product(*options):
        selected = {name: target for name, target in zip(names, assignment)
                    if target is not None}
        if best_key is not None and len(selected) < -best_key[0]:
            continue
        if any(dist(a.point, b.point) < 1.5 or dist(a.frontier, b.frontier) < 1.5
               for a, b in combinations(selected.values(), 2)):
            continue
        loads = projected.copy()
        for name, target in selected.items():
            loads[name] += target.distance
        # 优先让更多车推进，再尽量缩小最大的预计里程。
        key = (-len(selected), max(loads.values(), default=0.0), sum(loads.values()))
        if best_key is None or key < best_key:
            best_key, best_selection = key, selected
    return best_selection
