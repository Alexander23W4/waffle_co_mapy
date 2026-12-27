"""让探索节点先取消导航目标，再关闭仿真时钟和 Nav2。"""

import signal

from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.events.process import SignalProcess
from launch_ros.actions import Node


class _StopAfter:
    def __init__(self, *, stop_after, **kwargs):
        self._leader = stop_after
        # 独立进程组避免终端 Ctrl+C 越过 launch 的退出顺序。
        super().__init__(prefix='setsid', **kwargs)

    def _shutdown_process(self, context, *, send_sigint):
        if (not isinstance(context.locals.event, Shutdown) or self._leader.return_code is not None
                or self._subprocess_transport is None):
            return super()._shutdown_process(context, send_sigint=True)

        # 保留 launch 自带的超时和回收机制，只有 SIGINT 等待任务取消和记录写完。
        actions = super()._shutdown_process(context, send_sigint=False)
        if actions:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=self._leader,
                on_exit=[EmitEvent(event=SignalProcess(
                    signal_number=signal.SIGINT, process_matcher=lambda action: action is self))],
            )))
        return actions


class SimulationProcess(_StopAfter, ExecuteProcess):
    pass


class SimulationNode(_StopAfter, Node):
    pass
