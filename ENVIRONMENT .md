# 三车在线探索 | 环境与复现实验

本文记录本地已运行的三车探索环境，供团队配置 GitHub Actions 时参考。所有命令均在仓库根目录（含 `src/mse_bringup`）用 Bash 执行。课程要求和评分规则见 [README.md](README.md)。

## 本地环境

- Ubuntu 24.04.5 LTS（amd64），ROS 2 Jazzy，Gazebo Harmonic，Python 3.12.3。
- 本机包版本为 NumPy 1.26.4、OpenCV 4.6.0、Navigation2 1.3.14、SLAM Toolbox 2.8.5、ros_gz 1.0.25、TurtleBot3 Gazebo 2.3.7、rmw_cyclonedds_cpp 2.2.4。版本只用于对照，安装命令使用 Jazzy 软件源可用版本。
- 本地验证使用 VMware 图形仿真和 Mesa 软件渲染。下方无界面命令依据仓库启动文件整理，尚未在 GitHub Actions 上验证。

## 1. 安装和编译

从 Ubuntu 24.04 开始，先配置 ROS 2 Jazzy 的 apt 软件源，或用已配置该源的 Jazzy 镜像。下列命令使用 Bash 和 sudo，容器内用 root 时可去掉 sudo。首次构建需要网络。不要同时加载另一套同名课程包。

```bash
set -eo pipefail
test -d src/mse_bringup
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  build-essential cmake libboost-dev libtbb-dev libgl1-mesa-dri libegl-mesa0 \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-opencv python3-yaml python3-pytest \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-tf2-sensor-msgs ros-jazzy-tf2-geometry-msgs ros-jazzy-bondcpp ros-jazzy-interactive-markers \
  ros-jazzy-ament-cmake-pytest ros-jazzy-ament-cmake-gtest ros-jazzy-nav2-rotation-shim-controller \
  ros-jazzy-dwb-critics ros-jazzy-dwb-plugins ros-jazzy-rmw-cyclonedds-cpp
source /opt/ros/jazzy/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --symlink-install --executor sequential
```

## 2. 加载运行环境

每次新开终端或切换 Actions 步骤时，先重新执行本节命令。本机采用 Cyclone DDS 回环接口和本机单播发现，所有节点须在同一个网络命名空间。以下配置适合单机串行测试。并行实验应隔离进程、结果路径、ROS 域及 Gazebo 分区。

```bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=32 GZ_PARTITION=lab32
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p results
cat > results/cyclone.xml <<'XML'
<CycloneDDS xmlns="https://cdds.io/config">
 <Domain Id="any">
  <General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery>
 </Domain>
</CycloneDDS>
XML
export CYCLONEDDS_URI="file://$PWD/results/cyclone.xml"
ros2 pkg prefix mse_exploration
python3 -c 'import cv2, numpy; from mse_exploration import student_algorithm as a; print(a.__file__)'
```

## 3. 单次启动与自动评测

本地带窗口运行 `ros2 launch mse_bringup exploration.launch.py`。无界面批测在第 2 节的同一 Bash 环境执行以下命令。此模式会启动 Gazebo 服务端和无界面渲染，并关闭 RViz。

```bash
out=$(mktemp -d "$PWD/results/run-XXXXXXXX")
echo "$out"
ros2 launch mse_bringup exploration.launch.py gui:=false use_rviz:=false results_dir:="$out"
```

**自动化时不要一直等 launch 自行退出。** 课程在结果保存后仍保留现场。配置工作流时，把第 2 节的环境加载和本轮启动放在同一个步骤。用子进程运行上述启动命令，在父进程中执行以下步骤。

1. 每轮使用新的 `out`。监测 `$out/*/finished_*/summary.json` 和 `$out/*/timed_out_*/summary.json`。平台最后才写入 summary.json。单独的地图文件、手动快照或进度表均不足以判定完成。
2. 看到终态文件后记录结果，对本轮的 launch 子进程发送 SIGINT 并等待清理。若启动提前退出或超过工作流设定的实际时间上限，保留日志并将本轮标记为异常。课程的 1200 秒上限按仿真时间计算，实际耗时取决于机器性能。
3. 仅在 `evaluation.completed` 和 `evaluation.qualified` 同为真、`coverage >= 0.95` 且 `evaluation.score` 非空时计分。比较 `evaluation.max_distance` 的未舍入值，越小越好。未达标与超时单独统计，不能按零米参加排名。
4. 每个版本建议独立重复至少 3 轮，记录提交号、达标率、达标轮次最大里程的中位数和每轮原始成绩。首次先跑通一轮再批量运行。结果和日志作为实验产物留存。

## 4. 代码边界

只优化 `student_algorithm.py`，保留 `find_points(grid, robots, bounds)` 与 `select_points(grid, robots, candidates, busy)`。按课程 README 只读取平台传入的数据，不读预制地图、离线路线或仿真真值，不改导航、地图、评分、时限及仿真参数。只修改这个 Python 文件并采用上述软链接构建时，退出仿真后重新启动即可。

课程正式提交只交 `student_algorithm.py`。无需上传虚拟机、密钥、账户配置、编译目录或历史实验输出。
