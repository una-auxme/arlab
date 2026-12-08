"""slam_localization.launch.py

Starts SLAM Toolbox in localization mode on a saved posegraph (.posegraph + .data,
written by the movement orchestrator's map_save). Publishes /map and map -> odom.

Uses the same parameters file as mapping (slam_async.launch.py), only the
localization settings are overridden here. The node is named slam_toolbox like
in mapping, so the orchestrator monitors both the same way.

Based on: https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/launch/localization_launch.py

Maintainers:
    Luca Kahlenberg <luca.kahlenberg@uni-a.de>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import AndSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def launch_setup(context, *args, **kwargs):
    """Resolve arguments and assemble the SLAM Toolbox localization node with its lifecycle events.

    Args:
        context (LaunchContext): Context used to resolve the launch arguments.

    Returns:
        list: Launch actions for the localization node and its configure/activate events.

    Raises:
        RuntimeError: If map_start_pose does not have the form "x,y,yaw".
    """
    autostart = LaunchConfiguration("autostart")
    use_lifecycle_manager = LaunchConfiguration("use_lifecycle_manager")
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_params_file = LaunchConfiguration("slam_params_file").perform(context)
    map_file_name = LaunchConfiguration("map_file_name").perform(context)
    map_start_pose = LaunchConfiguration("map_start_pose").perform(context).strip()

    try:
        pose = [float(v) for v in map_start_pose.split(",")]
    except ValueError:
        pose = []
    if len(pose) != 3:
        raise RuntimeError(f'map_start_pose must be "x,y,yaw", got "{map_start_pose}"')

    # the start pose is always given explicitly, SLAM Toolbox does not support map_start_at_dock in localization mode
    localization_params = {
        "use_lifecycle_manager": use_lifecycle_manager,
        "use_sim_time": use_sim_time,
        "mode": "localization",
        "map_file_name": map_file_name,
        "map_start_pose": pose,
    }

    start_localization_slam_toolbox_node = LifecycleNode(
        parameters=[slam_params_file, localization_params],
        package="slam_toolbox",
        executable="localization_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        namespace="",
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(start_localization_slam_toolbox_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
        condition=IfCondition(AndSubstitution(autostart, NotSubstitution(use_lifecycle_manager))),
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=start_localization_slam_toolbox_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                LogInfo(msg="[LifecycleLaunch] Slamtoolbox node is activating."),
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(start_localization_slam_toolbox_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                ),
            ],
        ),
        condition=IfCondition(AndSubstitution(autostart, NotSubstitution(use_lifecycle_manager))),
    )

    return [start_localization_slam_toolbox_node, configure_event, activate_event]


def generate_launch_description():
    """Generate the launch description for SLAM Toolbox localization.

    Returns:
        LaunchDescription: LaunchDescription object containing the SLAM Toolbox localization node.
    """
    movement_share = get_package_share_directory("arlab_movement")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Automatically startup the slamtoolbox. Ignored when use_lifecycle_manager is true.",
            ),
            DeclareLaunchArgument(
                "use_lifecycle_manager",
                default_value="false",
                description="Enable bond connection during node activation",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true", description="Use simulation/Gazebo clock"),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=os.path.join(movement_share, "params", "slam_params.yaml"),
                description="Full path to the ROS2 parameters file to use for the slam_toolbox node",
            ),
            DeclareLaunchArgument(
                "map_file_name",
                default_value="/workspace/src/arlab/code/arlab_movement/map/my_map",
                description="Absolute path of the saved posegraph without extension (loads <path>.posegraph and <path>.data).",
            ),
            DeclareLaunchArgument(
                "map_start_pose",
                default_value="0.0,0.0,0.0",
                description='Start pose in the map frame as "x,y,yaw".',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
