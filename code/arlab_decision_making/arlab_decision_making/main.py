"""ROS 2 entry point for the Decision Making prototype."""

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from arlab_common_interfaces.msg import TtsOutput

from .blackboard import BTBlackboard
from .bt_controller import BehaviorTreeController
from .heartbeat_monitor import HeartbeatMonitor
from .recovery import RecoveryManager
from .state_machine import DecisionStateMachine


class DecisionMaker(Node):
    def __init__(self) -> None:
        super().__init__("decision_maker")

        task = self.declare_parameter("task", "laundry").value
        bt_tick_rate_hz = self.declare_parameter("bt_tick_rate_hz", 5.0).value
        if bt_tick_rate_hz <= 0:
            raise ValueError("BT tick rate must be positive")

        self.declare_parameter('robot_base_frame', 'ranger_base_link')
        self.declare_parameter('arm_frame', 'base_link')
        self.declare_parameter('snapshot_camera_frame', 'camera_gripper_color_optical_frame')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        logger = self.get_logger()
        blackboard = BTBlackboard()
        heartbeat = HeartbeatMonitor(node=self)
        heartbeat.freeze = True  # Wait for explicit release before starting.
        tts_publisher = self.create_publisher(TtsOutput, "tts_output", 10)

        self.controller = BehaviorTreeController(
            task=task,
            blackboard=blackboard,
            tts_publisher=tts_publisher,
            node=self,
        )
        self.machine = DecisionStateMachine(
            heartbeat=heartbeat,
            bt_controller=self.controller,
            recovery=RecoveryManager(log=logger.info),
            require_restart_authorization=False,  # Prototype only.
            log=logger.info,
        )

        self.task_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.05, self.machine.monitor_tick)
        self.create_timer(
            1.0 / bt_tick_rate_hz,
            self.machine.tick_bt,
            callback_group=self.task_group,
        )
        logger.warn("Simulation only: no hardware safety or action cancellation.")


def main(args=None) -> None:
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=2)
    node = None

    try:
        node = DecisionMaker()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        try:
            if node is not None:
                try:
                    node.controller.shutdown()
                finally:
                    executor.remove_node(node)
                    node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
