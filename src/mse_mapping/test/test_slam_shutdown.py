"""验证在没有 /clock 的情况下也能从各生命周期状态正常退出。"""
from pathlib import Path
import signal
import subprocess
import uuid

from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.srv import ChangeState, GetState
import pytest
import rclpy


@pytest.mark.parametrize('transitions, stop', [
    ([], signal.SIGINT),
    ([1], signal.SIGTERM),
    ([1, 3], signal.SIGINT),
    ([1, 3], signal.SIGTERM),
    ([1, 3, 4, 2], signal.SIGINT),
])
def test_shutdown(transitions, stop, tmp_path):
    executable = Path(get_package_prefix('mse_mapping')) / 'lib/mse_mapping/managed_slam'
    namespace = '/test_' + uuid.uuid4().hex
    log = tmp_path / 'slam.log'
    rclpy.init()
    node = rclpy.create_node('probe', namespace=namespace)
    state = node.create_client(GetState, 'slam_toolbox/get_state')
    change = node.create_client(ChangeState, 'slam_toolbox/change_state')
    try:
        with log.open('w') as out:
            child = subprocess.Popen([
                str(executable), '--ros-args', '-r', '__ns:=' + namespace,
                '-r', '__node:=slam_toolbox', '-p', 'use_sim_time:=true',
                '-r', '/clock:=' + namespace + '/clock', '-p', 'use_map_saver:=false',
                '-p', 'map_update_interval:=1.0', '-p', 'enable_interactive_mode:=false'],
                stdout=out, stderr=subprocess.STDOUT)
            try:
                assert state.wait_for_service(timeout_sec=6.), log.read_text()
                assert change.wait_for_service(timeout_sec=6.), log.read_text()
                for transition in transitions:
                    request = ChangeState.Request()
                    request.transition.id = transition
                    future = change.call_async(request)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
                    assert future.done() and future.result().success, log.read_text()
                child.send_signal(stop)
                assert child.wait(timeout=5.) == 0, log.read_text()
                assert 'SLAM lifecycle finalized' in log.read_text()
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
