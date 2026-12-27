"""用两个轻量进程验证 launch 的退出顺序，不需要启动 Gazebo。"""

import sys

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, Shutdown, TimerAction

from mse_simulation.shutdown import SimulationProcess


def test_wait_for_explorer(tmp_path):
    log = tmp_path / 'shutdown.txt'
    script = """
from pathlib import Path
import signal, sys, time

def stop(signum, frame):
    time.sleep(float(sys.argv[2]))
    with Path(sys.argv[1]).open('a') as f:
        print(sys.argv[3], file=f)
    sys.exit(0)

signal.signal(signal.SIGINT, stop)
signal.pause()
"""
    cmd = [sys.executable, '-c', script, str(log)]
    explorer = ExecuteProcess(cmd=[*cmd, '0.15', 'explorer'])
    simulator = SimulationProcess(stop_after=explorer, cmd=[*cmd, '0', 'simulator'])
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([
        explorer, simulator, TimerAction(period=0.6, actions=[Shutdown()]),
    ]))
    assert service.run() == 0
    assert explorer.return_code == simulator.return_code == 0
    assert log.read_text().splitlines() == ['explorer', 'simulator']
