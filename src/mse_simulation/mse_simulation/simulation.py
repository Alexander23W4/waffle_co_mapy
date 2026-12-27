"""在同一个 Gazebo 迷宫中生成机器人、桥接传感器，并融合轮速和 IMU。"""

from ament_index_python.packages import get_package_share_path
from launch.actions import AppendEnvironmentVariable, Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mse_simulation.robot import robot_sdf, robot_urdf
from mse_simulation.shutdown import SimulationNode, SimulationProcess


def on_gazebo_exit(event, context):
    if not context.is_shutdown:
        return [Shutdown(reason='Gazebo exited')]
    return []


def bridge_topics(name):
    # [ 表示 Gazebo → ROS，] 表示 ROS → Gazebo。
    return [
        f'/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'/{name}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        f'/{name}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    ]


def ekf_parameters(name):
    # 轮速提供车体系纵向速度和无侧滑约束。转向使用相对初始姿态的 IMU 航向及角速度。
    return {
        'use_sim_time': True, 'two_d_mode': True, 'frequency': 30.0,
        'odom_frame': name + '/odom', 'world_frame': name + '/odom',
        'base_link_frame': name + '/base_footprint', 'map_frame': name + '/map',
        'odom0': 'wheel_odom', 'odom0_queue_size': 5,
        'odom0_config': [i in (6, 7) for i in range(15)],
        'imu0': 'imu', 'imu0_queue_size': 30, 'imu0_relative': True,
        'imu0_config': [i in (5, 11) for i in range(15)],
    }


def robot_nodes(name, pose, sdf_path, urdf, laser_range, stop_after):
    sdf = robot_sdf(sdf_path, name, laser_range, pose['rgb'])
    urdf = robot_urdf(urdf, pose['rgb'])
    x, y, yaw = (str(pose[k]) for k in ('x', 'y', 'yaw'))
    return [
        Node(
            package='ros_gz_sim', executable='create', name=f'spawn_{name}',
            arguments=['-world', 'maze', '-name', name, '-string', sdf,
                       '-x', x, '-y', y, '-z', '0.01', '-Y', yaw],
            output='screen',
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=name, parameters=[{
                'use_sim_time': True,
                'robot_description': ParameterValue(urdf, value_type=str),
                'frame_prefix': name + '/',
            }],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            namespace=name, name='world_to_map', parameters=[{'use_sim_time': True}],
            arguments=['--x', x, '--y', y, '--yaw', yaw,
                       '--frame-id', 'world', '--child-frame-id', f'{name}/map'],
        ),
        SimulationNode(
            stop_after=stop_after, package='robot_localization', executable='ekf_node',
            exec_name='ekf_node', namespace=name,
            parameters=[ekf_parameters(name)], remappings=[('odometry/filtered', 'odom')],
        ),
    ]


def simulation(fleet, laser_range, gui, *, stop_after):
    share = get_package_share_path('mse_simulation')
    tb3 = get_package_share_path('turtlebot3_gazebo')
    model = 'turtlebot3_waffle_pi'
    sdf_path = tb3 / 'models' / model / 'model.sdf'
    urdf = (tb3 / 'urdf' / f'{model}.urdf').read_text()
    gz = ['gz', 'sim', '-r']
    if not gui:
        gz.extend(['-s', '--headless-rendering'])
    gz.append(str(share / 'worlds' / 'maze.sdf'))
    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(tb3 / 'models')),
        SimulationProcess(stop_after=stop_after, name='gz', cmd=gz,
                          output='screen', on_exit=on_gazebo_exit),
    ]
    topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/world/maze/control@ros_gz_interfaces/srv/ControlWorld',
    ]
    remaps = []
    for name, pose in fleet.items():
        actions.extend(robot_nodes(name, pose, sdf_path, urdf, laser_range, stop_after))
        topics.extend(bridge_topics(name))
        # EKF 是 odom → base_footprint 的唯一发布者。
        remaps.append((f'/{name}/odom', f'/{name}/wheel_odom'))
    actions.append(SimulationNode(
        stop_after=stop_after, package='ros_gz_bridge', executable='parameter_bridge',
        exec_name='parameter_bridge', name='sim_bridge',
        arguments=topics, remappings=remaps,
    ))
    return actions
