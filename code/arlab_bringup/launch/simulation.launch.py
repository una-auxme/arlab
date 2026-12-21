"""Launch the ARLab task stack against the Gazebo mobile manipulator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def launch_source(package, filename):
    return PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare(package), "launch", filename])
    )


def generate_launch_description():
    simulation = IncludeLaunchDescription(
        launch_source("manipulator_description", "manipulator.full.sim.launch.py"),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    task_stack = GroupAction(
        condition=UnlessCondition(LaunchConfiguration("simulation_only")),
        actions=[
            SetParameter(name="use_sim_time", value=True),
            IncludeLaunchDescription(launch_source("arlab_knowledge", "knowledge_launch.py")),
            Node(
                package="arlab_movement",
                executable="movement_orchestrator",
                parameters=[
                    PathJoinSubstitution([FindPackageShare("arlab_movement"), "params", "arlab_navigation_params.yaml"]),
                    PathJoinSubstitution([FindPackageShare("arlab_movement"), "params", "sim_navigation_params.yaml"]),
                    {"use_sim_time": True},
                ],
                output="screen",
            ),
            IncludeLaunchDescription(launch_source("arlab_manipulation", "launch.py")),
            IncludeLaunchDescription(
                launch_source("arlab_computer_vision", "object_detection_launch.py"),
                launch_arguments={"target_frame": "map"}.items(),
                condition=IfCondition(LaunchConfiguration("use_vision")),
            ),
            GroupAction(
                condition=IfCondition(LaunchConfiguration("use_tts")),
                actions=[
                    Node(package="arlab_speech_controller", executable="moshi_tts", output="screen"),
                    Node(
                        package="arlab_whisper",
                        executable="whisper",
                        name="whisper",
                        parameters=[
                            PathJoinSubstitution([
                                FindPackageShare("arlab_whisper"), "config", "whisper.yaml",
                            ]),
                        ],
                        output="screen",
                    ),
                ],
            ),
            LogInfo(msg="DecisionMaker starts paused and waits for a release on /system_freeze."),
            Node(
                package="arlab_decision_making",
                executable="decision_maker",
                parameters=[{"task": LaunchConfiguration("task")}],
                output="screen",
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "simulation_only", default_value="false",
            description="Start Gazebo, MoveIt, Nav2 and SLAM only.",
        ),
        DeclareLaunchArgument(
            "task", default_value="laundry", choices=["laundry", "pick_and_place"],
            description="Task handled by the DecisionMaker.",
        ),
        DeclareLaunchArgument(
            "use_vision", default_value="false",
            description="Start the object detection node for simulation camera data.",
        ),
        DeclareLaunchArgument(
            "use_tts", default_value="false",
            description="Start speech output via Moshi TTS and speech input via Whisper.",
        ),
        simulation,
        task_stack,
    ])
