"""
Launch file: depth_clip_relay.launch.py
Package: manipulator_ur_moveit_config
Maintainers:
    Christopher Müller <christopher.mueller@uni-a.de>
    Julian Schropp <julian-schropp@web.de>
    Marc Stumpp <marc.stumpp@uni-a.de>

Starts depth_clip_relay.py with the parameters from config/depth_clip_relay.yaml. The node turns the
gripper camera depth image into the point cloud that MoveIt's octomap reads (config/sensor3D.yaml).

This file is typically not called directly, it is included by ur_moveit.launch.py (argument
launch_depth_relay). Call it standalone to restart only the relay, e.g. while tuning its filters.
Needs the gripper camera depth topics and the TF floor_frame (ranger_base_link) -> camera_gripper_depth_optical_frame
for the floor filter, plus map_frame (world) -> camera when dedup_resolution > 0. MoveIt's octomap additionally needs
world -> camera.

use_sim_time defaults to false here, but ur_moveit.launch.py passes its own use_sim_time (default true):
on the real robot start ur_moveit.launch.py with use_sim_time:=false.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Declare the launch arguments and start the depth clip relay node.

    Returns:
        LaunchDescription containing the declared arguments and the relay node.
    """
    use_sim_time = LaunchConfiguration("use_sim_time")
    depth_relay_params_file = LaunchConfiguration("depth_relay_params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the simulation clock (/clock) if true",
            ),
            DeclareLaunchArgument(
                "depth_relay_params_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("manipulator_ur_moveit_config"), "config", "depth_clip_relay.yaml"]
                ),
                description="Parameter file for depth_clip_relay",
            ),
            Node(
                package="manipulator_ur_moveit_config",
                executable="depth_clip_relay.py",
                name="depth_clip_relay",
                output="screen",
                parameters=[depth_relay_params_file, {"use_sim_time": use_sim_time}],
            ),
        ]
    )
