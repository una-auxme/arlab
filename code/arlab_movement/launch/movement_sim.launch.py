"""movement_sim.launch.py

Bring-up for testing the movement stack in the Ranger simulation: starts the
simulation without its own SLAM/Nav2, the movement orchestrator with the sim
overrides (sim_navigation_params.yaml), the knowledge base and the entity placer.
By default the mapping and nav goals are sent automatically, so SLAM and Nav2
are started by the orchestrator as on the real robot.

Maintainers:
    Luca Kahlenberg <luca.kahlenberg@uni-a.de>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

# Orchestrator action driven by the auto-start block.
MOVEMENT_ACTION_NAME = "/movement/action"
MOVEMENT_ACTION_TYPE = "arlab_common_interfaces/action/MovementAction"


def _send_movement_goal(cmd: str) -> ExecuteProcess:
    """Build an ExecuteProcess that sends a single MovementAction goal via the ros2 CLI.

    Args:
        cmd (str): MovementAction command, e.g. "mapping" or "nav".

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


def generate_launch_description():
    """Generate the launch description for the movement sim bring-up.

    Returns:
        LaunchDescription: LaunchDescription object containing the movement sim bring-up.
    """
    params_dir = os.path.join(get_package_share_directory("arlab_movement"), "params")
    auto_start = IfCondition(LaunchConfiguration("auto_start"))

    # Ranger sim, SLAM and Nav2 are left to the orchestrator
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("manipulator_description"),
                "launch",
                "manipulator.full.sim.launch.py",
            )
        ),
        launch_arguments={
            "launch_slam": "false",
            "launch_nav2": "false",
            "launch_nav2_rviz": "true",
            "launch_rviz_moveit": LaunchConfiguration("launch_rviz_moveit"),
            "gazebo_gui": LaunchConfiguration("gazebo_gui"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("start_sim")),
    )

    knowledge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("arlab_knowledge"),
                "launch",
                "knowledge_launch.py",
            )
        ),
        condition=IfCondition(LaunchConfiguration("start_knowledge")),
    )

    # sim overrides are loaded on top of the default params
    orchestrator = Node(
        package="arlab_movement",
        executable="movement_orchestrator",
        output="screen",
        parameters=[
            os.path.join(params_dir, "arlab_navigation_params.yaml"),
            os.path.join(params_dir, "sim_navigation_params.yaml"),
        ],
    )

    entity_placer = Node(
        package="arlab_movement",
        executable="entity_placer",
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "auto_start",
                default_value="true",
                description="Automatically send the mapping and nav goals after startup. Set false to bring up nodes only.",
            ),
            DeclareLaunchArgument(
                "start_sim",
                default_value="true",
                description="Start the Ranger simulation. Set false if the simulation is already running.",
            ),
            DeclareLaunchArgument(
                "start_knowledge",
                default_value="true",
                description="Start the knowledge base (database + visualization) nodes. Set false if the KB is already running elsewhere.",
            ),
            DeclareLaunchArgument(
                "gazebo_gui",
                default_value="true",
                description="Start Gazebo with GUI.",
            ),
            DeclareLaunchArgument(
                "launch_rviz_moveit",
                default_value="false",
                description="Start MoveIt RViz. Not needed for movement, saves resources.",
            ),
            DeclareLaunchArgument(
                "mapping_delay",
                default_value="15.0",
                description="Seconds after startup before sending the mapping (SLAM) goal. Gazebo and the controllers need to be up.",
            ),
            DeclareLaunchArgument(
                "nav_delay",
                default_value="25.0",
                description="Seconds after startup before sending the nav goal. SLAM needs to publish the map/odom TF.",
            ),
            # every node of this launch, including the included ones, runs on Gazebo /clock
            SetParameter(name="use_sim_time", value=True),
            sim,
            knowledge,
            orchestrator,
            entity_placer,
            TimerAction(
                period=LaunchConfiguration("mapping_delay"),
                actions=[_send_movement_goal("mapping")],
                condition=auto_start,
            ),
            TimerAction(
                period=LaunchConfiguration("nav_delay"),
                actions=[_send_movement_goal("nav")],
                condition=auto_start,
            ),
        ]
    )
