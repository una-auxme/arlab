"""Local safety monitor node for Zirbi system submodules.

Tracks heartbeat messages from local module nodes and sends global heartbeat
messages to the CentralSafetyNode.

Checks in local_safety_checks(): output rate of the depth_clip_relay, which sends no heartbeat.

Maintainers:
   Marc Stumpp <marc.stumpp@uni-a.de>
"""

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Int32MultiArray
from sensor_msgs.msg import PointCloud2
from arlab_common_interfaces.msg import SafetyState, SafetyModule


class ManipulationLocalSafety(Node):
    """ROS2 node for local safety monitoring within a subsystem.

    Attributes:
        module_node_table (dict[int, bool]): Node ID -> alive status, see SafetyNode.msg.
            Nodes are added automatically on their first heartbeat.
        module_id (int): ID of the module from SafetyModule.msg.
        health_state (int): SafetyState.REGISTERING, SafetyState.OK or error code > 0.
        local_heartbeat_topic (str): Topic the module nodes send their heartbeats on.
        pub_global_heartbeat: Publisher for the `/global_heartbeat` topic.
    """

    def __init__(self) -> None:
        """Initialize node, subscriptions, publishers, and timer."""
        super().__init__(type(self).__name__)

        # node_id -> is_alive, nodes register automatically with their first heartbeat
        self.module_node_table: dict[int, bool] = {}

        # Module id defined in arlab_common_interfaces SafetyModule.msg
        self.module_id = SafetyModule.MANIPULATION  # Replace with actual module ID from SafetyModule.msg

        # Local heartbeat topic of the module, e.g., /arlab/movement/heartbeat for movement module
        self.declare_parameter("local_heartbeat_topic", "/arlab/manipulation/heartbeat")  # Replace module_name with actual module
        self.local_heartbeat_topic = str(self.get_parameter("local_heartbeat_topic").value)

        # Timer to reset the node table periodically
        self.timer = self.create_timer(0.1, self.reset_module_node_table)

        self.health_state = SafetyState.REGISTERING
        self.pub_global_heartbeat = self.create_publisher(
            Int32MultiArray,
            "/global_heartbeat",
            10,
        )
        self.create_subscription(
            Int32,
            self.local_heartbeat_topic,
            self.callback,
            10,
        )

        # depth_clip_relay check variables. Sends no heartbeat -> is watched by its output
        self.depth_clip_relay_topic = "/camera_gripper/depth_clipped/points"
        self.declare_parameter("depth_min_hz", 7.0)  # min. output rate of the relay (Hz)
        self.declare_parameter("depth_timeout_sec", 0.8)  # max. gap between two point clouds (sec)
        self.declare_parameter("depth_rate_window_sec", 2.0)  # window of the rate measurement (sec)
        # Counted from the start of this node, not from the first point cloud: a relay that never starts
        # is reported too. Must cover the startup of camera, camera_info and TF (sim: Gazebo).
        self.declare_parameter("depth_startup_time", 30.0)  # time after start until data must arrive (sec)

        self.depth_min_hz = float(self.get_parameter("depth_min_hz").value)
        self.depth_timeout_sec = float(self.get_parameter("depth_timeout_sec").value)
        self.depth_rate_window_sec = float(self.get_parameter("depth_rate_window_sec").value)
        self.depth_startup_time = float(self.get_parameter("depth_startup_time").value)
        self.depth_rate_low = False  # result of the last rate measurement, kept until the next one

        self.start_time = time.monotonic()
        self.depth_last_msg = None  # time of the last point cloud received, None = none yet
        self.depth_count = 0  # output received since depth_count_start
        self.depth_count_start = time.monotonic()

        # Count the poutput of the depth_clip_relay. raw=True: only arrival counts, no check of quality.
        self.create_subscription(PointCloud2, self.depth_clip_relay_topic, self.depth_clip_relay_callback, 10, raw=True)

    def pub_module_heartbeat(self) -> None:
        """Publish a global heartbeat to the CentralSafetyNode.

        Notes:
            - health_state is SafetyState.REGISTERING for initial registration.
            - health_state is SafetyState.OK → normal operation.
            - Any other value → error code for CentralSafetyNode.
            - Constants are defined in arlab_common_interfaces.
        """
        msg = Int32MultiArray()
        msg.data = [self.module_id, self.health_state]
        self.get_logger().debug(f"Publishing heartbeat: {list(msg.data)}")
        self.pub_global_heartbeat.publish(msg)

        # Reset health_state after publishing
        self.health_state = SafetyState.OK

    def callback(self, msg: Int32) -> None:
        """Handle heartbeat messages from local module nodes.

        Args:
            msg: Node ID of the publisher from SafetyNode.msg as `std_msgs/Int32`.

        Notes:
            - Unknown node IDs are added to module_node_table.
        """
        self.get_logger().debug(f"Received local heartbeat: {msg.data}")
        node_id = msg.data
        self.module_node_table[node_id] = True

    def depth_clip_relay_callback(self, _msg: bytes) -> None:
        """Record the arrival of an output (point cloud) from the depth_clip_relay.

        Args:
            _msg: Serialized PointCloud2 (raw=True), not used.
        """
        self.depth_last_msg = time.monotonic()
        self.depth_count += 1

    def reset_module_node_table(self) -> None:
        """Reset the is_alive state of tracked nodes.

        Notes:
            - Marks non-responsive nodes with their ID in health_state.
              The node ID is the error code for a node timeout, see SafetyNode.msg.
            - Runs local_safety_checks.
            - Sends updated heartbeat to CentralSafetyNode.
        """
        for node_id, is_alive in self.module_node_table.items():
            if not is_alive:
                # Error encoding for CentralSafetyNode
                self.health_state = node_id
            else:
                self.module_node_table[node_id] = False

        self.local_safety_checks()
        self.pub_module_heartbeat()

    def local_safety_checks(self) -> None:
        """Run all checks of the module and put the first error into health_state.

        Notes:
            - Every check runs in every cycle, so each one keeps its own state up to date.
            - A heartbeat timeout found before keeps priority (one code per cycle).
        """
        errors = [
            self.check_depth_relay(),
            # add new checks here
        ]
        for error in errors:
            if error != SafetyState.OK and self.health_state == SafetyState.OK:
                self.health_state = error

    def check_depth_relay(self) -> int:
        """Check the output of the depth_clip_relay.

        Returns:
            int: SafetyState.OK, MANIPULATION_DEPTH_RELAY_NO_DATA (no data within the timeout)
            or MANIPULATION_DEPTH_RELAY_RATE_LOW (rate of the last window too low).
        """
        now = time.monotonic()
        elapsed = now - self.depth_count_start

        # Startup: no check yet, and the startup is not counted into the rate
        if now - self.start_time < self.depth_startup_time:
            self.depth_count, self.depth_count_start = 0, now
            return SafetyState.OK

        if self.depth_last_msg is None or now - self.depth_last_msg > self.depth_timeout_sec:
            self.depth_count, self.depth_count_start = 0, now  # an outage is not counted into the rate
            return SafetyState.MANIPULATION_DEPTH_RELAY_NO_DATA

        # Measure the rate once per window, keep the result until the next measurement
        if elapsed >= self.depth_rate_window_sec:
            self.depth_rate_low = self.depth_count / elapsed < self.depth_min_hz
            self.depth_count, self.depth_count_start = 0, now

        if self.depth_rate_low:
            return SafetyState.MANIPULATION_DEPTH_RELAY_RATE_LOW
        return SafetyState.OK


def main(args=None) -> None:
    """Main entry point for LocalSafety."""
    rclpy.init(args=args)

    my_ros2_node = ManipulationLocalSafety()
    my_ros2_node.pub_module_heartbeat()

    try:
        rclpy.spin(my_ros2_node)
    finally:
        my_ros2_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
