"""task_navigation.launch.py

Bring-up of the movement stack during RoboCup tasks: starts the movement
orchestrator, the local safety monitor (movement_local_safety) and, by default,
the knowledge base. Then automatically triggers SLAM Toolbox localization on the
map saved during the mapping drive and Nav2, so the robot can navigate on that map.

Map and start pose come from the orchestrator parameters (localization_map,
localization_start_pose).

Maintainers:
    Luca Kahlenberg <luca.kahlenberg@uni-a.de>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

MOVEMENT_ACTION_NAME = "/movement/action"
MOVEMENT_ACTION_TYPE = "arlab_common_interfaces/action/MovementAction"


def _send_movement_goal(cmd: str) -> ExecuteProcess:
    """Build an ExecuteProcess that sends a single MovementAction goal via the ros2 CLI.

    Args:
        cmd (str): MovementAction command, e.g. "localization" or "nav".

    Returns:
        ExecuteProcess: Process that sends the goal with enable set to true.
    """
    return ExecuteProcess(
        cmd=[
            "ros2",
            "action",
            "send_goal",
            MOVEMENT_ACTION_NAME,
            MOVEMENT_ACTION_TYPE,
            f"{{cmd: {cmd}, enable: true}}",
        ],
        output="screen",
    )


def launch_setup(context, *args, **kwargs):
    """Resolve arguments and assemble the orchestrator, safety monitor and auto-start timers.

    Args:
        context (LaunchContext): Context used to resolve the launch arguments.

    Returns:
        list: Launch actions for the knowledge base, orchestrator, safety monitor and auto-start timers.
    """
    params_file = LaunchConfiguration("params_file").perform(context)
    auto_start = LaunchConfiguration("auto_start").perform(context) == "true"
    start_knowledge = LaunchConfiguration("start_knowledge").perform(context) == "true"
    use_sim = LaunchConfiguration("use_sim").perform(context) == "true"
    localization_delay = float(LaunchConfiguration("localization_delay").perform(context))
    nav_delay = float(LaunchConfiguration("nav_delay").perform(context))

    # sim overrides are loaded on top of params_file
    orchestrator_params = [params_file]
    if use_sim:
        orchestrator_params.append(
            os.path.join(get_package_share_directory("arlab_movement"), "params", "sim_navigation_params.yaml")
        )

    orchestrator = Node(
        package="arlab_movement",
        executable="movement_orchestrator",
        output="screen",
        parameters=orchestrator_params,
    )

    local_safety = Node(
        package="arlab_movement",
        executable="movement_local_safety",
        output="screen",
    )

    actions = [orchestrator, local_safety]

    # knowledge base launch, move_to_entity gets the entity poses from it
    if start_knowledge:
        knowledge = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("arlab_knowledge"),
                    "launch",
                    "knowledge_launch.py",
                )
            )
        )
        actions.insert(0, knowledge)

    # every node of this launch, including the included ones, runs on Gazebo /clock
    if use_sim:
        actions.insert(0, SetParameter(name="use_sim_time", value=True))

    if auto_start:
        # start localization, wait for the map -> odom TF, then start Nav2
        actions.append(TimerAction(period=localization_delay, actions=[_send_movement_goal("localization")]))
        actions.append(TimerAction(period=nav_delay, actions=[_send_movement_goal("nav")]))

    return actions


def generate_launch_description():
    """Generate the launch description for the task navigation bring-up.

    Returns:
        LaunchDescription: LaunchDescription object containing the task navigation bring-up.
    """
    default_params_file = os.path.join(
        get_package_share_directory("arlab_movement"),
        "params",
        "arlab_navigation_params.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "auto_start",
                default_value="true",
                description="Automatically send the localization and nav goals after startup. Set false to bring up nodes only.",
            ),
            DeclareLaunchArgument(
                "start_knowledge",
                default_value="true",
                description="Start the knowledge base (database + visualization) nodes. Set false if the KB is already running elsewhere.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="Full path to the movement orchestrator parameters file.",
            ),
            DeclareLaunchArgument(
                "use_sim",
                default_value="false",
                description="Load the Ranger sim overrides (sim_navigation_params.yaml) and use sim time. Does not start the simulation.",
            ),
            DeclareLaunchArgument(
                "localization_delay",
                default_value="2.0",
                description="Seconds to wait after startup before sending the localization (SLAM Toolbox) goal.",
            ),
            DeclareLaunchArgument(
                "nav_delay",
                default_value="10.0",
                description="Seconds to wait after startup before sending the nav goal. Localization needs to publish the map/odom TF.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
