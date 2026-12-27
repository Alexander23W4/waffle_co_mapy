"""在独立话题上检查速度节点的定位与指令超时，无需 Gazebo。"""

from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
import rclpy
from tf2_msgs.msg import TFMessage


def test_guard():
    key = 'traffic_' + uuid.uuid4().hex
    first, second = key + '_a', key + '_b'
    executable = Path(get_package_prefix('mse_traffic')) / 'lib/mse_traffic/traffic_guard'
    rclpy.init()
    node = rclpy.create_node(key)
    tf = node.create_publisher(TFMessage, f'/{key}/tf', 10)
    speed = node.create_publisher(Twist, f'/{first}/cmd_vel_nav', 1)
    received = []
    node.create_subscription(Twist, f'/{first}/cmd_vel', received.append, 1)
    command = Twist()
    command.linear.x = 0.25
    command.angular.z = 0.3

    def observe(expected, *, send=True, peer=True, duration=0.65):
        received.clear()
        end = time.monotonic() + duration
        while time.monotonic() < end:
            transforms = []
            for robot, x in [(first, 0.), (second, 1.)]:
                if robot == second and not peer:
                    continue
                t = TransformStamped()
                t.header.frame_id = 'map'
                t.header.stamp = node.get_clock().now().to_msg()
                t.child_frame_id = robot + '/base_footprint'
                t.transform.translation.x = x
                t.transform.rotation.w = 1.0
                transforms.append(t)
            tf.publish(TFMessage(transforms=transforms))
            if send:
                speed.publish(command)
            rclpy.spin_once(node, timeout_sec=0.04)
        assert len(received) >= 2 and received[-2:] == [expected, expected]

    proc = subprocess.Popen([
        str(executable), '--ros-args', '-p', f'robot_names:=[{first}, {second}]',
        '-r', f'/tf:=/{key}/tf', '-r', f'/tf_static:=/{key}/tf_static',
        '-r', f'__node:={key}_guard'])
    try:
        deadline = time.monotonic() + 6.
        while not speed.get_subscription_count() or not tf.get_subscription_count():
            assert proc.poll() is None and time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=0.05)
        observe(Twist(), peer=False)
        observe(command)
        observe(Twist(), send=False)
        observe(command)
        observe(Twist(), peer=False)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=5.)
        node.destroy_node()
        rclpy.try_shutdown()
