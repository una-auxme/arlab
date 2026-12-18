"""
Launch file for testing the ARLab Manipulation orchestrator system.

This launch file starts all relevant ROS2 nodes for the manipulation pipeline,
including service nodes, Python orchestrator, and C++ subscriber nodes.

Maintainer:
    Sofia Öttl <sofia.oettl@uni-a.de>
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Generate a ROS2 launch description for orchestrator nodes.

    Nodes started:
        1. GetGrippingParameter service node
           - Provides gripping force, grip modes, and object weight for manipulator.
        2. Force monitor Python node
           - Watches the hand force sensors and reports a lost object.
        3. Orchestrator Python node
           - Handles action requests, queries knowledge, computes grasp/placement.
        4. OrchestratorSubscriber C++ node
           - Subscribes to orchestrator data for downstream MoveIt or robot control.

    Returns:
        LaunchDescription: LaunchDescription object containing all nodes.
    """
    ld = LaunchDescription()

    # Service node for providing gripping force recommendations
    GetParameter = Node(package="arlab_manipulation", executable="gripping_parameter")

    # Force monitor node that detects load drops on the hand force sensors
    ForceMonitor = Node(package="arlab_manipulation", executable="force_monitor")

    # Python orchestrator node that handles perception and planning
    Orchestrator = Node(package="arlab_manipulation", executable="orchestrator")

    # C++ subscriber node for orchestrator data (for MoveIt or robot control)
    Manipulation_CPP = Node(package="arlab_manipulation_cpp", executable="Manipulation_CPP")

    local_safety_node = Node(
        package="arlab_manipulation",
        executable="manipulation_local_safety",
        parameters=[
            {
                "local_heartbeat_topic": "/arlab/manipulation/heartbeat",
                # depth_clip_relay check, see manipulation_local_safety.py
                "depth_min_hz": 7.0,
                "depth_timeout_sec": 0.8,
                "depth_rate_window_sec": 2.0,
                "depth_startup_time": 30.0,
            },
        ],
    )

    # Add nodes to the launch description
    ld.add_action(GetParameter)
    ld.add_action(ForceMonitor)
    ld.add_action(Orchestrator)
    ld.add_action(Manipulation_CPP)
    ld.add_action(local_safety_node)

    return ld
