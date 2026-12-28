"""作业提交文件。只修改本文件，保留两个函数的名称、参数和返回格式。

坐标为 map 坐标系下的 (x, y)，单位米。两个函数均可使用 robots 中的
position、distance（累计里程）和 busy。可以自行增加辅助函数、类及常量。
"""

from math import dist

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
    # 最近距离优先。每次取剩余车与目标中距离最短的一对。
    pairs = [(name, target) for name, targets in candidates.items() for target in targets]
    selected = {}
    for name, target in sorted(pairs, key=lambda pair: pair[1].distance):
        if name in selected:
            continue
        # 已在执行的任务由平台预先过滤。这里避开本轮刚为其他车选中的点。
        if any(dist(target.point, other.point) < 1.5 or
               dist(target.frontier, other.frontier) < 1.5 for other in selected.values()):
            continue
        selected[name] = target
    return selected
