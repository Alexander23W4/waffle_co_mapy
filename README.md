# 三机器人自主探索作业

三台 TurtleBot3 Waffle Pi 在同一个 Gazebo 迷宫中协作建图。请设计找点与选点算法，完成全队建图后，让行驶里程最长的那台车尽量少走。

**只修改并提交 [student_algorithm.py](src/mse_exploration/mse_exploration/student_algorithm.py)**，保留文件名和两个函数签名。可以在同一文件中添加辅助函数、类和算法参数。提交时无须附带整个工作区、地图或实验结果。

## 编译和运行

使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。以下命令从解压后的 `task` 根目录执行。首次使用请先安装 ROS 2、colcon 和 rosdep，完成 rosdep 初始化和更新。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch mse_bringup exploration.launch.py
```

各车就绪后会自动分配目标。终端打印每次分配、到达和最终成绩。按一次 **Ctrl+C** 退出并等待清理完成。使用以上软链接构建后，单独修改学生文件只需退出并重新启动仿真。

在新终端中进入本工作区根目录，执行以下命令即可再次运行。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mse_bringup exploration.launch.py
```

- 只显示 RViz 时追加 `gui:=false`。无界面运行时追加 `gui:=false use_rviz:=false`。
- 同名 ROS 包只能加载一套。若机器上有其他版本，请在干净终端中加载本工作区，用 `ros2 pkg prefix mse_exploration` 检查路径。
- 同一 ROS 域只运行一组仿真。多台电脑共用网络时，可在同一实验的所有终端设置相同的 `ROS_DOMAIN_ID` 和 `GZ_PARTITION`，并与其他组区分。

## 学生接口

平台每个仿真秒调度一次。数据就绪且允许探索时，按下列顺序调用学生函数。停稳观察期间仍会调用这两个函数。函数运行期间会占用探索节点的执行线程，请避免休眠、阻塞式读写和无界循环。

### 1. 找点

```python
def find_points(grid, robots, bounds):
    ...
    return [(x1, y1), (x2, y2)]
```

提供的基准算法从已知空闲区与未知区交界处提取前沿，去除细小空隙和墙边区域，每段前沿取一个靠近中心的候选点。可自行改写检测、采样和聚类方式。无候选时返回 `[]`。

| 输入                         | 含义                                                                 |
| -------------------------- | ------------------------------------------------------------------ |
| `grid.cells[row, col]`     | 只读二维 NumPy 数组，-1 表示未知，0 表示空闲，100 表示占用。需要修改像素时用 `grid.cells.copy()` |
| `grid.resolution`          | 每个栅格的边长，单位米                                                        |
| `grid.world(col, row)`     | 栅格中心转换为 `map` 坐标系下的 `(x, y)`，单位米                                   |
| `grid.index((x, y))`       | 地图坐标转换为 `(col, row)`。用 `grid.contains(col, row)` 检查范围              |
| `bounds`                   | 任务范围 `(xmin, ymin, xmax, ymax)`，单位米                                |
| `robots[name]['position']` | 该车当前的 `(x, y)`                                                     |
| `robots[name]['distance']` | 该车从本轮开始累计行驶的米数                                                     |
| `robots[name]['busy']`     | 该车是否正在执行任务                                                         |

`name` 为 `robot_0`、`robot_1`、`robot_2`。两次调用收到独立的地图副本和状态快照。地图的原点与大小可能变化，跨帧记录点位时请保留米制坐标。

### 2. 选点

```python
def select_points(grid, robots, candidates, busy):
    ...
    return {name: target}
```

平台对找点结果去重，检查地图边界、墙体、代价地图连通性、安全余量、失败记录和已有目标。每个探索点会针对不同机器人尝试在附近寻找安全落点。通过检查仍可能遇到动态障碍或 Nav2 规划失败。

| 输入                 | 含义                            |
| ------------------ | ----------------------------- |
| `candidates[name]` | 可分配给该车的目标列表。仅部分空闲车有这个键，列表可以为空 |
| `target.frontier`  | 原始探索点坐标                       |
| `target.point`     | 平台计算的实际导航落点坐标                 |
| `target.distance`  | 该车当前位置到落点的直线距离，单位米。实际绕墙路径可能更长 |
| `busy[name]`       | 已有任务的目标对象，平台预先排除冲突候选          |

返回字典的值必须是 **本轮该车候选列表里的原始对象**。可以只分配部分车辆，或返回 `{}`。基准算法将所有车与目标的组合按直线距离从小到大排序，依次选取无冲突组合。平台按返回顺序复核，同一批目标的落点之间和前沿点之间均需至少相隔 1.5 米。

不可修改导航、建图、里程计、评分规则、时限、仿真参数或其他源文件。算法只使用接口提供的数据，在程序运行过程中不要读取预制地图或仿真真值，在编写代码阶段可以读取，不要直接调用 ROS 服务或控制车辆。可使用 Python 标准库、NumPy 和 OpenCV。

## 什么时候结束

从三车首次就绪并启用探索开始计时。以下三个条件连续满足 **15 个仿真秒**，实验就自动结束并保存结果。

- 学生算法没有下发新的有效导航目标。即使 `find_points()` 仍返回候选点，`select_points()` 也可以返回 `{}`。
- 三台车都没有在途任务，包括尚在等待确认或取消的任务。
- 三台车均已停稳。每台车的前向速度绝对值小于 0.01 m/s，角速度绝对值小于 0.03 rad/s。

观察期间如果有新任务或任何一台车移动，需重新停稳并等待完整的 15 秒。暂停分配、数据未就绪或算法抛出异常也会重置观察时间。即使三车从未出发，只要正常返回空分配并满足以上条件，实验也会结束。

## 怎样比较结果

**先看覆盖率，再比较最大行驶距离。** 在结束时记录固定任务区域内的地图覆盖率。已知空闲格和占用格均计入已知，尚未进入地图的区域计入未知。达到 95% 时仍可继续探索，低于 95% 也能正常结束。

- 覆盖率 **≥ 95%** 时结果达标。以三车累计行驶距离的最大值 **J = max(D₀, D₁, D₂)** 比较，越小越好。
- 覆盖率 **< 95%** 或无法计算时，保存地图和实际里程，标记为未达标，不计分。

里程由融合里程计的连续位置变化计算，单位米。比较使用未舍入的数值。假设三车里程为 63.54、99.27、61.50 米，覆盖率恰好为 95%，该轮的最大里程为 99.27 米，结果达标。另一轮即使最大里程只有 50 米，覆盖率为 94.9% 时也不达标。

在 `finished_*/summary.json` 中查看 `coverage`（0～1）、`evaluation.max_distance`（米）和 `evaluation.qualified`（是否达标）。`evaluation.completed` 表示正常结束。达标时 `evaluation.score` 为最大里程，未达标时为 `null`。

满 1200 个仿真秒仍未正常结束时进入 `timed_out`，取消剩余任务并保存诊断记录。超时、中断和手动快照均不计分。结束后保留仿真现场，按 **Ctrl+C** 退出，再启动下一轮。
