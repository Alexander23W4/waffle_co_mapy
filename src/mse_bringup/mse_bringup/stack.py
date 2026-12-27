"""按车管理生命周期，同一台车先激活 SLAM，再启动依赖地图的导航。"""

from launch.actions import TimerAction
from launch_ros.actions import Node

from mse_simulation.shutdown import SimulationNode


SERVERS = {
    'controller_server': 'nav2_controller',
    'planner_server': 'nav2_planner',
    'behavior_server': 'nav2_behaviors',
    'bt_navigator': 'nav2_bt_navigator',
}


def managed_nodes(name, *, stop_after, slam_params, laser_range, nav_params):
    # 保留 map → odom → base_footprint，直到控制器完成最后一次坐标变换。
    nodes = [SimulationNode(
        stop_after=stop_after, package='mse_mapping', executable='managed_slam',
        exec_name='managed_slam',
        name='slam_toolbox', namespace=name, output='screen',
        parameters=[str(slam_params), {
            'use_sim_time': True, 'use_lifecycle_manager': True,
            'max_laser_range': laser_range,
        }],
    )]
    for executable, package in SERVERS.items():
        nodes.append(SimulationNode(
            stop_after=stop_after, package=package, executable=executable,
            exec_name=executable, namespace=name,
            # 跟踪路径和恢复动作都先经过速度仲裁器。
            remappings=[('cmd_vel', 'cmd_vel_nav')] if executable in (
                'controller_server', 'behavior_server') else [],
            output='screen', parameters=[str(nav_params)],
        ))
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        namespace=name, name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['slam_toolbox', *SERVERS]}],
    )
    # 让服务端先完成 DDS 发现，减少启动时 change_state 回复丢失的风险。
    nodes.append(TimerAction(period=1.0, actions=[manager]))
    return nodes
