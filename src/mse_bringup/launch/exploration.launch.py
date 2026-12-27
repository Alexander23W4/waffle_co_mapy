"""自主探索启动配置。"""

import atexit
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from mse_bringup.fleet import navigation_view, write_parameters
from mse_bringup.stack import managed_nodes
from mse_simulation.robot import robots
from mse_simulation.shutdown import SimulationNode
from mse_simulation.simulation import simulation


def start(context):
    share = get_package_share_path('mse_bringup')
    fleet = robots(3)
    tmp = TemporaryDirectory(prefix='mse_navigation_')
    atexit.register(tmp.cleanup)
    folder = Path(tmp.name)
    write_parameters(share, folder, fleet)
    laser_range = 30.0
    gui = IfCondition(LaunchConfiguration('gui')).evaluate(context)
    params = {'use_sim_time': True, 'robot_names': list(fleet)}
    settings = get_package_share_path('mse_exploration') / 'config' / 'exploration.yaml'
    explorer = Node(
        package='mse_exploration', executable='goal_assigner', output='screen',
        parameters=[str(settings), params, {
            'results_dir': str(Path(LaunchConfiguration('results_dir').perform(context))
                               .expanduser().resolve()),
            'laser_range': laser_range,
            'autostart': IfCondition(LaunchConfiguration('autostart')).evaluate(context),
        }],
    )
    actions = simulation(fleet, laser_range, gui, stop_after=explorer)
    actions.extend([
        explorer,
        SimulationNode(
            stop_after=explorer, package='mse_traffic', executable='traffic_guard',
            parameters=[params], output='screen', on_exit=Shutdown(reason='traffic_guard exited'),
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='world_to_map', parameters=[{'use_sim_time': True}],
            arguments=['--frame-id', 'world', '--child-frame-id', 'map'],
        ),
        Node(
            package='mse_mapping', executable='laser_footprint_filter', output='screen',
            parameters=[params, {'robot_radius': 0.24}],
        ),
        Node(package='mse_mapping', executable='map_merge', output='screen',
             parameters=[params]),
    ])
    # 错开 DDS 发现高峰。服务和 TF 全部就绪后，分配器才会发送目标。
    for index, name in enumerate(fleet):
        nodes = managed_nodes(
            name, stop_after=explorer, laser_range=laser_range,
            slam_params=folder / f'{name}_slam.yaml', nav_params=folder / f'{name}_nav2.yaml',
        )
        actions.append(TimerAction(period=1.5 * (index + 1), actions=nodes))

    if IfCondition(LaunchConfiguration('use_rviz')).evaluate(context):
        config = navigation_view(share / 'rviz' / 'navigation.rviz', fleet)
        view = folder / 'navigation.rviz'
        view.write_text(yaml.safe_dump(config, sort_keys=False))
        actions.append(Node(
            package='rviz2', executable='rviz2', parameters=[{'use_sim_time': True}],
            arguments=['-d', str(view)], output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('results_dir', default_value='results',
                              description='Parent directory for experiment records'),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false'],
                              description='Start assigning goals automatically'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Open Gazebo'),
        DeclareLaunchArgument('use_rviz', default_value='true', choices=['true', 'false'],
                              description='Open RViz'),
        OpaqueFunction(function=start),
    ])
