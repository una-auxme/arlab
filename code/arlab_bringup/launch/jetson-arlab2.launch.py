"""Speech controller launch file

Launch configuration:
    Starts the `moshi_tts` node from `arlab_speech_controller`
    Configures the voice file used for speech synthesis
    Sets the maximum offset parameter for playback

Maintainers:
    Peter Viechter <peter.viechter@uni-a.de>
    Daniel Gabler <daniel.gabler@uni-a.de>
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate the launch description for the speech controller running on Jetson 2.

    Returns:
        LaunchDescription: Launch description that starts the `moshi_tts` node with
        the configured voice file and playback parameters.
    """

    voice_launch = Node(
        package="arlab_speech_controller",
        executable="moshi_tts",
        parameters=[
            {
                "voice": "/workspace/src/arlab/Fast Lars opmitized 9s.wav",
                "max_offset": 400,
            }
        ],
    )

    enable_ui = DeclareLaunchArgument(
        "enable_ui",
        default_value="true",
        description="Start the Zirbi graphical user interface",
    )

    ui_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("arlab_ui"),
                    "launch",
                    "zirbi_display.launch.py",
                ]
            )
        ),
        condition=IfCondition(LaunchConfiguration("enable_ui")),
    )

    return LaunchDescription([enable_ui, voice_launch, ui_launch])
