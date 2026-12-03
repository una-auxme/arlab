"""Launch file: depth_clip_relay.launch.py
Package: manipulator_ur_moveit_config

Starts depth_clip_relay.py, which turns the gripper camera depth image into the range-limited
point cloud /camera_gripper/depth_clipped/points that MoveIt's octomap reads (config/sensor3D.yaml).

Included by ur_moveit.launch.py (argument launch_depth_relay). Can also be started on its own,
e.g. to restart the relay while tuning its filters without restarting move_group.

Needs: the camera topics /camera_gripper/depth/{image_rect_raw,camera_info} and the TF
world -> camera_gripper_depth_optical_frame (arlab_calibration/gripper_camera_pose.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    depth_relay_params_file = LaunchConfiguration("depth_relay_params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Using or not time from simulation",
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
