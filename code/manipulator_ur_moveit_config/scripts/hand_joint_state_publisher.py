#!/usr/bin/env python3
"""Publish the Mia hand joint states on /joint_states, based on the mia_hand_driver data stream.

Why: manipulator_mobile.urdf.xacro contains the Mia hand. On the real robot the hand is driven by
mia_hand_driver (needed by arlab_manipulation_cpp for its grasp actions), which only publishes
mia_hand_msgs/JointData and no sensor_msgs/JointState. Without joint states for the hand joints,
robot_state_publisher publishes no finger TFs, MoveIt considers the robot state incomplete and the
octomap self-filter cannot mask the hand.

What it does:
    - switches on the driver's joint position stream (data_streams/joints/positions/switch)
    - maps JointData (thumb/index/mrl, rad) to j_thumb_fle / j_index_fle / j_mrl_fle
    - derives j_thumb_opp from the index angle, like mia_hand_description's
      ThumbJointOpposition::get_opposition_ang() (linear transmission, saturated to the limits)
    - publishes at a fixed rate with a current stamp; the mimic joints (j_ring_fle, j_little_fle)
      are derived by robot_state_publisher / MoveIt

Until the first driver message arrives (or if the driver is not running) the fallback parameters
are published (defaults = SRDF state "hand_open"), so the TF tree is always complete.
Do NOT run this together with a joint_state_broadcaster for the hand (e.g. in simulation).
"""

import math

import rclpy
from mia_hand_msgs.msg import JointData
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

FALLBACK_JOINTS = (("j_thumb_fle", 0.0), ("j_thumb_opp", -0.4), ("j_index_fle", 0.0), ("j_mrl_fle", 0.0))

# Defaults from mia_hand_description/calibration/joint_limits_default.yaml and
# transmission_config_default.yaml (the files manipulator_mobile.urdf.xacro uses).
THUMB_OPP_MIN = -0.628
THUMB_OPP_MAX = 0.0
TH_OPP_START_CLOSE_INDEX_ANGLE = -0.6536
TH_OPP_STOP_CLOSE_INDEX_ANGLE = 0.0731


class HandJointStatePublisher(Node):
    def __init__(self):
        super().__init__("hand_joint_state_publisher")
        self.declare_parameter("prefix", "")
        self.declare_parameter("rate", 25.0)
        self.declare_parameter("driver_ns", "/mia_hand")
        self.declare_parameter("thumb_opp_min", THUMB_OPP_MIN)
        self.declare_parameter("thumb_opp_max", THUMB_OPP_MAX)
        self.declare_parameter("th_opp_start_close_index_angle", TH_OPP_START_CLOSE_INDEX_ANGLE)
        self.declare_parameter("th_opp_stop_close_index_angle", TH_OPP_STOP_CLOSE_INDEX_ANGLE)
        for name, default in FALLBACK_JOINTS:
            self.declare_parameter(name, default)

        driver_ns = self.get_parameter("driver_ns").value.rstrip("/")
        self.latest = None  # dict joint name -> position, from the driver

        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.sub = self.create_subscription(
            JointData, f"{driver_ns}/data_streams/joints/positions/data", self.on_joint_data, 10
        )
        self.switch_client = self.create_client(SetBool, f"{driver_ns}/data_streams/joints/positions/switch")
        self.stream_requested = False
        self.switch_timer = self.create_timer(1.0, self.request_stream)
        self.timer = self.create_timer(1.0 / self.get_parameter("rate").value, self.tick)

    def request_stream(self):
        """Switch on the driver's joint position stream; retried until the driver accepts it."""
        if self.stream_requested or not self.switch_client.service_is_ready():
            return
        self.stream_requested = True
        self.switch_client.call_async(SetBool.Request(data=True)).add_done_callback(self.on_stream_switched)

    def on_stream_switched(self, future):
        result = future.result()
        if result is not None and result.success:
            self.get_logger().info("Mia hand joint position stream enabled.")
            self.switch_timer.cancel()
        else:
            msg = result.message if result is not None else "no response"
            self.get_logger().warn(f"Enabling Mia hand joint position stream failed ({msg}), retrying.")
            self.stream_requested = False

    def thumb_opposition(self, index_angle):
        """Same transmission model as mia_hand_description ThumbJointOpposition::get_opposition_ang()."""
        opp_min = self.get_parameter("thumb_opp_min").value
        opp_max = self.get_parameter("thumb_opp_max").value
        start = self.get_parameter("th_opp_start_close_index_angle").value
        stop = self.get_parameter("th_opp_stop_close_index_angle").value
        scale = (opp_max - opp_min) / (stop - start)
        offset = opp_min - scale * start
        opp = scale * (math.floor(index_angle * 1000.0) / 1000.0) + offset
        if opp <= opp_min:
            opp = opp_min + 0.02
        elif opp >= opp_max:
            opp = opp_max - 0.02
        return opp

    def on_joint_data(self, msg):
        self.latest = {
            "j_thumb_fle": msg.thumb_data,
            "j_thumb_opp": self.thumb_opposition(msg.index_data),
            "j_index_fle": abs(msg.index_data),
            "j_mrl_fle": msg.mrl_data,
        }

    def tick(self):
        prefix = self.get_parameter("prefix").value
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [prefix + name for name, _ in FALLBACK_JOINTS]
        if self.latest is not None:
            msg.position = [float(self.latest[name]) for name, _ in FALLBACK_JOINTS]
        else:
            msg.position = [float(self.get_parameter(name).value) for name, _ in FALLBACK_JOINTS]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = HandJointStatePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
