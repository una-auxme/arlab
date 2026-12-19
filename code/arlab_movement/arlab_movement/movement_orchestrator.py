#!/usr/bin/env python3
"""movement_orchestrator.py

Action server that starts and stops the robot's navigation stack on demand.

Clients (e.g. the behavior trees in arlab_decision_making) send a MovementAction
goal with a `cmd` and an `enable` flag. The orchestrator runs SLAM Toolbox and Nav2
as launch subprocesses, saves the current map to file and optionally to the
knowledge base (arlab_knowledge), and can run auto-annotation: triggering CV
snapshots while the robot drives, so detected objects are added to the map.
Commands: mapping, localization, nav, auto_annotate, map_save, move_to_entity, stop_all.

Maintainers:
    Jonas Platzer
    Luca Kahlenberg <luca.kahlenberg@uni-a.de>
"""

import math
import os
import signal
import subprocess
import threading
from datetime import datetime
import time
from typing import Optional, Tuple
import shlex

import rclpy
import rclpy.executors
from arlab_common_interfaces.action import MovementAction, VisionSnapshotAction
from arlab_common_interfaces.msg import VisionSnapshotResponse
from arlab_knowledge_interfaces.srv import AddMap, GetPose
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.action.server import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Bool, Int32
from std_srvs.srv import Trigger
from arlab_knowledge_interfaces.msg import Result
from arlab_common_interfaces.msg import SafetyNode, SafetyState
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
import tf2_ros


class NavErr:
    """
    Error codes reported in MovementAction.Result.error_code.

    Grouped by area: process handling (-2x), map saving (-3x), auto-annotation (-4x), move to entity (-5x).
    """

    OK = 1
    UNDEFINED = 0
    BAD_COMMAND = -10
    PROCESS_START_FAILED = -20
    PROCESS_STOP_FAILED = -21
    SLAM_MODE_CONFLICT = -22
    MAP_SAVE_FAILED = -30
    DB_SERVICE_UNAVAILABLE = -31
    DB_SAVE_FAILED = -32
    DB_SERVICE_FAILED = -33
    POSEGRAPH_SAVE_FAILED = -34
    ANNOTATE_SERVER_UNAVAILABLE = -40
    NAV2_SERVER_UNAVAILABLE = -50
    NAV2_GOAL_REJECTED = -51
    NAV2_FAILED = -52
    NAV2_CANCELLED = -53
    NO_APPROACH_POSE = -54


class NavigationOrchestrator(Node):
    """
    Node owning the navigation subprocesses, map saving and auto-annotation.
    """

    def __init__(self):
        super().__init__("navigation_orchestrator")

        # services/subscriptions mutually exclusive, actions reentrant so a running goal does not block other callbacks
        self.service_group = MutuallyExclusiveCallbackGroup()
        self.action_group = ReentrantCallbackGroup()

        # defaults, overridden by ../params/arlab_navigation_params.yaml
        self.declare_parameter("map_path", "/workspace/src/arlab/code/arlab_movement/map/my_map")
        self.declare_parameter("use_timestamp", False)
        self.declare_parameter("save_to_database", False)
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("database_service", "/arlab/knowledge/add_map")
        self.declare_parameter("database_timeout", 10.0)
        # SLAM Toolbox posegraph (.posegraph + .data), needed to localize on the map later
        self.declare_parameter("save_posegraph", True)
        self.declare_parameter("serialize_service", "/slam_toolbox/serialize_map")
        self.declare_parameter("serialize_timeout", 10.0)
        self.declare_parameter("slam_launch_file", "slam_async.launch.py")
        self.declare_parameter("slam_params_file", "slam_params.yaml")
        # SLAM Toolbox localization on a saved posegraph, uses slam_params_file as well
        self.declare_parameter("localization_launch_file", "slam_localization.launch.py")
        self.declare_parameter("localization_map", "")  # posegraph path without extension, empty uses map_path
        self.declare_parameter("localization_start_pose", [0.0, 0.0, 0.0])  # x, y, yaw of the robot in the map frame
        self.declare_parameter("nav_launch_file", "nav2.launch.py")
        self.declare_parameter("nav_params_file", "nav2_params.yaml")

        # heartbeat to the local movement_local_safety node
        self.declare_parameter("heartbeat_period", 0.05)  # seconds between heartbeat messages
        self.declare_parameter("local_heartbeat_topic", "/arlab/movement/heartbeat")  # must match movement_local_safety

        # stack monitor, failures are reported to movement_local_safety
        self.declare_parameter("local_safety_error_topic", "/arlab/movement/safety_error")  # must match movement_local_safety
        self.declare_parameter("stack_grace_period", 15.0)  # seconds after a start before lifecycle states are checked

        # auto-annotation: thresholds deciding when a CV snapshot is taken
        self.declare_parameter("snapshot_action_name", "/vision/snapshot")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("annotate_tick_period", 1.0)  # seconds between checks for snapshot conditions
        self.declare_parameter("annotate_min_dist", 0.75)  # m moved since last snapshot
        self.declare_parameter("annotate_min_yaw", 0.5)  # rad turned since last snapshot
        self.declare_parameter("annotate_min_interval", 6.0)  # min interval in seconds between snapshots
        self.declare_parameter("annotate_max_speed", 0.10)  # only fire when slower than this
        self.declare_parameter("annotate_max_yaw_rate", 0.20)  # only fire when turning slower than this
        self.declare_parameter("annotate_server_timeout", 10.0)

        # move to entity params
        self.declare_parameter("nav_server_timeout", 10.0)
        self.declare_parameter("get_pose_service", "/arlab/knowledge/get_pose")
        self.declare_parameter("navigate_action", "/navigate_to_pose")
        self.declare_parameter("robot_base_frame", "base_footprint")
        self.declare_parameter("approach_distance", 0.0)  # m from entity center, 0 drives to the raw entity pose

        self.map_path = str(self.get_parameter("map_path").value)
        self.use_timestamp = bool(self.get_parameter("use_timestamp").value)
        self.save_to_database = bool(self.get_parameter("save_to_database").value)
        self.map_topic = str(self.get_parameter("map_topic").value)
        self.database_service = str(self.get_parameter("database_service").value)
        self.database_timeout = float(self.get_parameter("database_timeout").value)
        self.save_posegraph = bool(self.get_parameter("save_posegraph").value)
        self.serialize_service = str(self.get_parameter("serialize_service").value)
        self.serialize_timeout = float(self.get_parameter("serialize_timeout").value)
        self.slam_launch_file = str(self.get_parameter("slam_launch_file").value)
        self.slam_params_file = self._resolve_params_file(str(self.get_parameter("slam_params_file").value))
        self.localization_launch_file = str(self.get_parameter("localization_launch_file").value)
        self.localization_map = str(self.get_parameter("localization_map").value) or self.map_path
        self.localization_start_pose = [float(v) for v in self.get_parameter("localization_start_pose").value]
        if len(self.localization_start_pose) != 3:
            raise ValueError(f"localization_start_pose must be [x, y, yaw], got {self.localization_start_pose}")
        self.get_logger().info(f"Localization posegraph: {self.localization_map}, start pose: {self.localization_start_pose}")
        self.nav_launch_file = str(self.get_parameter("nav_launch_file").value)
        self.nav_params_file = self._resolve_params_file(str(self.get_parameter("nav_params_file").value))
        self.use_sim_time = bool(self.get_parameter("use_sim_time").value)

        self.current_map: Optional[OccupancyGrid] = None

        # Popen handles of the launched subprocesses, None when not running
        self.slam_process: Optional[subprocess.Popen] = None
        self.nav_process: Optional[subprocess.Popen] = None
        # "mapping" or "localization" while slam_process runs, both share the slam_toolbox node
        self.slam_mode: Optional[str] = None
        # guards the handles, the monitor callbacks run in parallel to execute_callback
        self._process_lock = threading.Lock()
        # monotonic start times for the stack grace period
        self._slam_started_at = 0.0
        self._nav_started_at = 0.0

        # auto-annotation state, reset on every start
        self.annotate_active = False
        self._snapshot_in_flight = False
        self._last_snap_pose: Optional[Tuple[float, float, float]] = None
        self._last_snap_time = 0.0
        self._latest_odom: Optional[Odometry] = None
        self._annotate_timer = None
        self._odom_sub = None
        self._snap_lock = threading.Lock()

        # move to entity clients, etc
        self.get_pose_service = str(self.get_parameter("get_pose_service").value)
        self.navigate_action = str(self.get_parameter("navigate_action").value)
        self.nav_server_timeout = float(self.get_parameter("nav_server_timeout").value)
        self.get_pose_client = self.create_client(GetPose, self.get_pose_service, callback_group=self.service_group)
        self.nav_client = ActionClient(self, NavigateToPose, self.navigate_action, callback_group=self.action_group)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.robot_base_frame = str(self.get_parameter("robot_base_frame").value)

        # cache latest /map so map_save can send it to the knowledge base
        self.map_subscription = self.create_subscription(OccupancyGrid, self.map_topic, self.map_callback, 10)

        # AddMap client, only created if maps are stored in the knowledge base
        self.database_client = None
        if self.save_to_database:
            self.database_client = self.create_client(AddMap, self.database_service, callback_group=self.service_group)
            self.get_logger().info(f"Database client created: {self.database_service}")

        # SLAM Toolbox serialize client, only created if the posegraph is saved with the map
        self.serialize_client = None
        if self.save_posegraph:
            self.serialize_client = self.create_client(SerializePoseGraph, self.serialize_service, callback_group=self.service_group)

        # main interface, one goal per command, see execute_callback
        self._action_server = ActionServer(
            self,
            MovementAction,
            "/movement/action",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.action_group,
        )

        # auto-annotation: client for the CV snapshot action + topic telling the operator to hold position while a snapshot runs
        self.snapshot_action_name = str(self.get_parameter("snapshot_action_name").value)
        self.snapshot_client = ActionClient(self, VisionSnapshotAction, self.snapshot_action_name, callback_group=self.action_group)
        self.annotating_pub = self.create_publisher(Bool, "/arlab/movement/annotating", 10)

        # heartbeat
        self.heartbeat_period = float(self.get_parameter("heartbeat_period").value)
        self.local_heartbeat_topic = str(self.get_parameter("local_heartbeat_topic").value)

        self.heartbeat_group = MutuallyExclusiveCallbackGroup()
        self.heartbeat_pub = self.create_publisher(Int32, self.local_heartbeat_topic, 10)
        self.heartbeat_timer = self.create_timer(self.heartbeat_period, self.heartbeat_callback, callback_group=self.heartbeat_group)

        # monitor subprocesses (nav2, slam)
        self.stack_grace_period = float(self.get_parameter("stack_grace_period").value)
        self.local_safety_error_topic = str(self.get_parameter("local_safety_error_topic").value)
        self.safety_error_pub = self.create_publisher(Int32, self.local_safety_error_topic, 10)

        self.monitor_group = MutuallyExclusiveCallbackGroup()
        self.nav2_active_client = self.create_client(Trigger, "/lifecycle_manager_navigation/is_active", callback_group=self.monitor_group)
        self.slam_state_client = self.create_client(GetState, "/slam_toolbox/get_state", callback_group=self.monitor_group)
        self.monitor_timer = self.create_timer(1.0, self._monitor_stack, callback_group=self.monitor_group)
        self._nav2_check_pending = False
        self._slam_check_pending = False

        self.get_logger().info("NavigationOrchestrator ActionServer started.")
        self.get_logger().info("Action name: /movement/action")

    # map subscription
    def map_callback(self, msg: OccupancyGrid):
        """
        Cache the latest occupancy grid map.

        Only used when saving to the knowledge base. The file save uses
        map_saver_cli, which subscribes to /map itself.

        Args:
            msg (OccupancyGrid): The current map published by SLAM or Nav2.
        """
        self.current_map = msg
        self.get_logger().debug("Map updated.")

    # action callbacks
    def goal_callback(self, goal_request: MovementAction.Goal):
        """
        Accept every incoming MovementAction goal.

        The cmd is not checked here. Unknown cmds are still accepted and fail in
        `execute_callback` with error_code BAD_COMMAND.


        Args:
            goal_request (MovementAction.Goal): The requested action goal.

        Returns:
            GoalResponse: ACCEPT to allow execution of the goal.
        """
        self.get_logger().info(f"Goal: cmd='{goal_request.cmd}', enable={goal_request.enable}, entityid={goal_request.entityid}")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """
        Stop all subprocesses and auto-annotation on cancel.

        Cancelling any goal works as a stop for the whole navigation stack,
        not only for the cancelled command.

        Args:
            goal_handle: The active action goal handle.

        Returns:
            CancelResponse: ACCEPT to confirm cancellation.
        """
        self.get_logger().warning("Cancel requested; stopping all navigation processes.")
        self.stop_all()
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """
        Execute a MovementAction goal.

        Commands:
          - mapping: start/stop SLAM Toolbox
          - localization: start/stop SLAM Toolbox localization on the saved posegraph
          - nav: start/stop Nav2
          - auto_annotate: start/stop CV snapshot triggering
          - map_save: save the map to file, optionally the SLAM Toolbox posegraph and the knowledge base, enable is ignored
          - move_to_entity: move to the pose of the knowledge base entity `entityid` with Nav2, enable is ignored
          - stop_all: stop everything above, enable is ignored

        Publishes status feedback during execution. The goal always ends as
        succeeded, the outcome is reported in result.success and result.error_code.

        Args:
            goal_handle: The active action goal handle.

        Returns:
            MovementAction.Result: Result containing error_code, message, and success.
        """
        cmd = (goal_handle.request.cmd or "").strip().lower()
        enable = bool(goal_handle.request.enable)

        feedback = MovementAction.Feedback()

        def publish_status(text: str):
            feedback.status = text
            goal_handle.publish_feedback(feedback)

        publish_status(f"Executing cmd='{cmd}' enable={enable}")

        err = NavErr.UNDEFINED
        msg = "UNDEFINED"

        try:
            if cmd == "mapping":
                err, msg = self.set_mapping(enable, publish_status)
            elif cmd == "localization":
                err, msg = self.set_localization(enable, publish_status)
            elif cmd == "nav":
                err, msg = self.set_nav(enable, publish_status)
            elif cmd == "auto_annotate":
                err, msg = self.set_auto_annotate(enable, publish_status)
            elif cmd == "map_save":
                err, msg = self.save_map(publish_status)
            elif cmd == "move_to_entity":
                err, msg = self.move_to_entity(goal_handle.request.entityid, goal_handle, publish_status)
            elif cmd == "stop_all":
                publish_status("Stopping all navigation processes")
                self.stop_all()
                err, msg = NavErr.OK, "Stopped all navigation processes"
            else:
                err, msg = NavErr.BAD_COMMAND, f"Unknown cmd '{cmd}'."
        except Exception as e:
            err, msg = NavErr.UNDEFINED, f"Exception while executing '{cmd}': {e}"

        result = MovementAction.Result()
        result.error_code = int(err)
        result.message = str(msg)
        result.success = bool(err == NavErr.OK)

        publish_status(f"Done: success={result.success} err={result.error_code}")

        if goal_handle.is_active:
            goal_handle.succeed()

        return result

    # heartbeat callback
    def heartbeat_callback(self):
        """
        Publish a heartbeat message to the local movement_local_safety node.

        The message contains the node ID of this orchestrator, which is
        defined in arlab_common_interfaces/msg/SafetyNode.
        """
        self.heartbeat_pub.publish(Int32(data=SafetyNode.MOVEMENT_ORCHESTRATOR))

    # monitor subprocesses
    def _monitor_stack(self):
        """
        Check if SLAM Toolbox and Nav2 are running and active while expected to.

        The process exit is always checked. The lifecycle state is only checked
        after `stack_grace_period`, since both stacks need a while to activate.
        An unanswered request from the previous tick counts as a failure.
        """
        now = time.monotonic()

        # local copies, the handles can be replaced by execute_callback meanwhile
        nav_proc = self.nav_process
        if nav_proc is not None:
            if nav_proc.poll() is not None:
                self._report_stack_failure("nav2", nav_proc, "launch process exited")
            elif now - self._nav_started_at < self.stack_grace_period:
                pass
            elif self._nav2_check_pending:
                self._report_stack_failure("nav2", nav_proc, "lifecycle manager not responding")
            elif not self.nav2_active_client.service_is_ready():
                self._report_stack_failure("nav2", nav_proc, "is_active service not available")
            else:
                self._nav2_check_pending = True
                future = self.nav2_active_client.call_async(Trigger.Request())
                future.add_done_callback(lambda f: self._on_nav2_active(f, nav_proc))

        slam_proc = self.slam_process
        if slam_proc is not None:
            if slam_proc.poll() is not None:
                self._report_stack_failure("slam", slam_proc, "launch process exited")
            elif now - self._slam_started_at < self.stack_grace_period:
                pass
            elif self._slam_check_pending:
                self._report_stack_failure("slam", slam_proc, "slam_toolbox not responding")
            elif not self.slam_state_client.service_is_ready():
                self._report_stack_failure("slam", slam_proc, "get_state service not available")
            else:
                self._slam_check_pending = True
                future = self.slam_state_client.call_async(GetState.Request())
                future.add_done_callback(lambda f: self._on_slam_state(f, slam_proc))

    def _report_stack_failure(self, stack: str, proc: subprocess.Popen, reason: str):
        """
        Handle a failed Nav2 or SLAM Toolbox stack.

        Stops what is left of the stack and clears its handle, so the failure is
        reported once and the next enable starts the stack fresh. Publishes the
        matching SafetyState error code to movement_local_safety.

        Ignored if the handle no longer is `proc`, i.e. the stack was stopped or
        restarted since the check, so a fresh stack is not stopped by a stale result
        and its pending flag is left untouched.

        Args:
            stack (str): "nav2" or "slam".
            proc (subprocess.Popen): The process handle that was checked.
            reason (str): Human-readable failure reason for the log.
        """
        with self._process_lock:
            if stack == "nav2":
                if self.nav_process is not proc:
                    return
                self._nav2_check_pending = False
                name, code = "Nav2", SafetyState.MOVEMENT_NAV2_FAILED
                self.nav_process, _, _ = self._stop_process(self.nav_process, name)
            else:
                if self.slam_process is not proc:
                    return
                self._slam_check_pending = False
                name, code = "SLAM Toolbox", SafetyState.MOVEMENT_SLAM_FAILED
                self.slam_process, _, _ = self._stop_process(self.slam_process, name)
                self.slam_mode = None

        self.get_logger().error(f"{name} failure: {reason}")
        self.safety_error_pub.publish(Int32(data=code))

    def _on_nav2_active(self, future, proc: subprocess.Popen):
        """
        Handle the response of the Nav2 is_active service for the checked process `proc`.

        Ignored if Nav2 was stopped or restarted since the request.
        """
        if self.nav_process is not proc:
            return
        self._nav2_check_pending = False
        response = future.result()
        if not response.success:
            self._report_stack_failure("nav2", proc, f"lifecycle manager reports not active: {response.message}")

    def _on_slam_state(self, future, proc: subprocess.Popen):
        """
        Handle the response of the SLAM Toolbox get_state service for the checked process `proc`.

        Ignored if SLAM Toolbox was stopped or restarted since the request.
        """
        if self.slam_process is not proc:
            return
        self._slam_check_pending = False
        response = future.result()
        if response.current_state.id != State.PRIMARY_STATE_ACTIVE:
            self._report_stack_failure("slam", proc, f"state is not active: {response.current_state.label}")

    # process helpers
    @staticmethod
    def _resolve_params_file(path: str) -> str:
        """
        Resolve a params file relative path to arlab_movement/params.

        Args:
            path (str): Relative or absolute path to the params file.

        Returns:
            str: Absolute path or empty if 'path' is empty.
        """
        if not path or os.path.isabs(path):
            return path
        return os.path.join(get_package_share_directory("arlab_movement"), "params", path)

    def _stack_launch_cmd(self, launch_file: str, params_arg: str, params_file: str) -> list:
        """
        Build the ros2 launch command for a navigation stack.

        Args:
            launch_file (str): launch file in arlab_movement.
            params_arg (str): launch argument name for the params file.
            params_file (str): absolute path to params file, empty to keep default.

        Returns:
            list: command and arguments for '_start_process'.
        """
        cmd = ["ros2", "launch", "arlab_movement", launch_file, f"use_sim_time:={str(self.use_sim_time).lower()}"]
        if params_file:
            cmd.append(f"{params_arg}:={params_file}")
        return cmd

    def _start_process(self, cmd_list, name: str) -> Tuple[Optional[subprocess.Popen], int, str]:
        """
        Launch a command as a subprocess in its own process group.

        The command runs in bash with the workspace sourced, so `ros2 launch`
        finds our packages. The own process group lets `_stop_process` reach the
        launch file and every node it started. Waits 2 s to catch commands that
        exit immediately, e.g. a missing package.

        Args:
            cmd_list (list[str]): Command and arguments to execute.
            name (str): Human-readable process name for logging.

        Returns:
            Tuple:
                - subprocess.Popen or None: Handle to the started process
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        self.get_logger().info(f"Starting {name}: {' '.join(cmd_list)}")
        try:
            env = os.environ.copy()
            workspace_setup = "/workspace/install/setup.bash"
            sourced_cmd = [
                "bash",
                "-c",
                f"source {workspace_setup} && {shlex.join(cmd_list)}",
            ]

            proc = subprocess.Popen(
                sourced_cmd,
                preexec_fn=os.setsid,
                env=env,
                stdout=None,  # no stdout, otherwise processes might hang if buffer fills up
                stderr=None,
                text=True,
            )

            # give the process time to start, catch immediate exits
            time.sleep(2.0)

            if proc.poll() is not None:
                return None, NavErr.PROCESS_START_FAILED, f"{name} exited immediately"

            return proc, NavErr.OK, f"{name} started"
        except Exception as e:
            return None, NavErr.PROCESS_START_FAILED, f"Failed to start {name}: {e}"

    def _stop_process(self, proc: Optional[subprocess.Popen], name: str) -> Tuple[Optional[subprocess.Popen], int, str]:
        """
        Stop a subprocess started by `_start_process`.

        Sends SIGINT to its process group, same as Ctrl+C on the launch.
        Does not wait for the process to exit. The group id equals the pid
        (started with setsid), so this also works after `poll()` reaped the
        leader while other nodes of the group are still running.

        Args:
            proc (subprocess.Popen or None): The process to stop.
            name (str): Human-readable process name for logging.

        Returns:
            Tuple:
                - None or subprocess.Popen: None if stopped, original handle if failed
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        if proc is None:
            return None, NavErr.OK, f"{name} not running"
        self.get_logger().info(f"Stopping {name}...")
        try:
            os.killpg(proc.pid, signal.SIGINT)
            return None, NavErr.OK, f"{name} stopped"
        except ProcessLookupError:
            return None, NavErr.OK, f"{name} already stopped"
        except Exception as e:
            return proc, NavErr.PROCESS_STOP_FAILED, f"Failed to stop {name}: {e}"

    # commands
    def set_mapping(self, enable: bool, publish_status) -> Tuple[int, str]:
        """
        Start or stop SLAM Toolbox (async) via `slam_launch_file` with `slam_params_file`.

        Args:
            enable (bool): True to start SLAM Toolbox, False to stop it.
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        cmd = self._stack_launch_cmd(self.slam_launch_file, "slam_params_file", self.slam_params_file)
        return self._set_slam("mapping", cmd, enable, publish_status)

    def set_localization(self, enable: bool, publish_status) -> Tuple[int, str]:
        """
        Start or stop SLAM Toolbox localization via `localization_launch_file` with `slam_params_file`.

        Loads the posegraph `localization_map` saved by map_save and starts at
        `localization_start_pose`.

        Args:
            enable (bool): True to start SLAM Toolbox localization, False to stop it.
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        cmd = self._stack_launch_cmd(self.localization_launch_file, "slam_params_file", self.slam_params_file)
        cmd.append(f"map_file_name:={self.localization_map}")
        cmd.append("map_start_pose:=" + ",".join(str(v) for v in self.localization_start_pose))
        return self._set_slam("localization", cmd, enable, publish_status)

    def _set_slam(self, mode: str, cmd_list: list, enable: bool, publish_status) -> Tuple[int, str]:
        """
        Start or stop SLAM Toolbox in `mode`.

        Mapping and localization both run the slam_toolbox node, so only one of
        them can run at a time. Starting or stopping the other mode is rejected
        while one is running.

        Args:
            mode (str): "mapping" or "localization".
            cmd_list (list[str]): Launch command for `mode`, see `_stack_launch_cmd`.
            enable (bool): True to start SLAM Toolbox, False to stop it.
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        with self._process_lock:
            running = self.slam_process is not None and self.slam_process.poll() is None
            if running and self.slam_mode != mode:
                return NavErr.SLAM_MODE_CONFLICT, f"SLAM Toolbox is running in {self.slam_mode} mode, stop it first"
            # on every handle change: a request to the previous process may never be answered
            if enable:
                if running:
                    return NavErr.OK, f"SLAM already running in {mode} mode"
                publish_status(f"Starting {mode} (SLAM Toolbox)")
                self._slam_check_pending = False
                self._slam_started_at = time.monotonic()
                self.slam_process, err, msg = self._start_process(cmd_list, "SLAM Toolbox")
                self.slam_mode = mode if self.slam_process is not None else None
                return err, msg
            publish_status(f"Stopping {mode} (SLAM Toolbox)")
            self._slam_check_pending = False
            self.slam_process, err, msg = self._stop_process(self.slam_process, "SLAM Toolbox")
            if self.slam_process is None:
                self.slam_mode = None
            return err, msg

    def set_nav(self, enable: bool, publish_status) -> Tuple[int, str]:
        """
        Start or stop Nav2 via `nav_launch_file` with `nav_params_file`.

        This node only manages the stack, navigation goals are sent to Nav2 directly.

        Args:
            enable (bool): True to start Nav2, False to stop it.
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        with self._process_lock:
            # on every handle change: a request to the previous process may never be answered
            if enable:
                if self.nav_process is None or self.nav_process.poll() is not None:
                    publish_status("Starting navigation (Nav2)")
                    self._nav2_check_pending = False
                    self._nav_started_at = time.monotonic()
                    self.nav_process, err, msg = self._start_process(
                        self._stack_launch_cmd(self.nav_launch_file, "params_file", self.nav_params_file),
                        "Nav2",
                    )
                    return err, msg
                return NavErr.OK, "Nav2 already running"
            publish_status("Stopping navigation (Nav2)")
            self._nav2_check_pending = False
            self.nav_process, err, msg = self._stop_process(self.nav_process, "Nav2")
            return err, msg

    # auto-annotation
    def set_auto_annotate(self, enable: bool, publish_status) -> Tuple[int, str]:
        """
        Start or stop periodic CV snapshots that auto-annotate the map.

        Used during mapping drives to fill the knowledge base with detected
        objects. When enabled, subscribes to odometry and starts a timer that
        evaluates the snapshot condition checks on each tick, see `_annotate_tick`.
        Warns if SLAM is not running, since object poses need the map frame.

        Args:
            enable (bool): True to start auto-annotation, False to stop it.
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        if enable:
            if self.annotate_active:
                return NavErr.OK, "auto-annotation already running"
            if self.slam_process is None or self.slam_process.poll() is not None:
                self.get_logger().warning("auto_annotate started without SLAM running. map frame may be unavailable.")
            timeout = float(self.get_parameter("annotate_server_timeout").value)
            if not self.snapshot_client.wait_for_server(timeout_sec=timeout):
                return NavErr.ANNOTATE_SERVER_UNAVAILABLE, (f"Snapshot action '{self.snapshot_action_name}' not available")
            publish_status("Starting auto-annotation (CV snapshots)")

            self._last_snap_pose = None
            self._last_snap_time = 0.0
            self._latest_odom = None

            self._odom_sub = self.create_subscription(
                Odometry,
                str(self.get_parameter("odom_topic").value),
                self._odom_callback,
                10,
                callback_group=self.service_group,
            )

            period = float(self.get_parameter("annotate_tick_period").value)
            self._annotate_timer = self.create_timer(period, self._annotate_tick, callback_group=self.action_group)
            self.annotate_active = True
            return NavErr.OK, "auto-annotation started"

        publish_status("Stopping auto-annotation")
        self._teardown_annotation()
        return NavErr.OK, "auto-annotation stopped"

    def _teardown_annotation(self):
        """Cancel the annotation timer and remove the odom subscription if active."""
        self.annotate_active = False
        if self._annotate_timer is not None:
            self._annotate_timer.cancel()
            self._annotate_timer = None
        if self._odom_sub is not None:
            self.destroy_subscription(self._odom_sub)
            self._odom_sub = None

    def _odom_callback(self, msg: Odometry):
        """
        Cache the latest odometry data for speed and turn rate checks.

        Args:
            msg (Odometry): The latest odometry message.
        """
        self._latest_odom = msg

    def _annotate_tick(self):
        """
        Evaluate the snapshot condition checks and fire a snapshot when all pass.

        Gates / Checks:
        - Auto-annotation is active, odometry was received and no snapshot is in flight
        - The robot is moving slowly (linear speed and turn rate below threshold) for a stable frame
        - A minimum time interval has elapsed since the last snapshot
        - The robot has moved or turned enough since the last snapshot, to avoid duplicate snapshots of the same view
        """
        if not self.annotate_active or self._latest_odom is None:
            return
        with self._snap_lock:
            if self._snapshot_in_flight:
                return

        x, y, yaw, speed, yaw_rate = self._pose_from_odom(self._latest_odom)
        now = self.get_clock().now().nanoseconds * 1e-9

        if speed > float(self.get_parameter("annotate_max_speed").value):
            return
        if yaw_rate > float(self.get_parameter("annotate_max_yaw_rate").value):
            return

        if now - self._last_snap_time < float(self.get_parameter("annotate_min_interval").value):
            return

        if self._last_snap_pose is not None:
            moved = math.hypot(x - self._last_snap_pose[0], y - self._last_snap_pose[1])
            turned = abs(self._angle_diff(yaw, self._last_snap_pose[2]))
            if moved < float(self.get_parameter("annotate_min_dist").value) and turned < float(
                self.get_parameter("annotate_min_yaw").value
            ):
                return

        self._fire_snapshot(x, y, yaw, now)

    def _fire_snapshot(self, x: float, y: float, yaw: float, now: float):
        """
        Send one /vision/snapshot goal and publish to /arlab/movement/annotating.

        Records the snapshot pose/time up front so the gates advance even while
        the goal is in flight, marks the snapshot as in flight to prevent
        overlap.
        Entities are written to the knowledge base by the vision node itself.

        Args:
            x (float): X position of the robot in m.
            y (float): Y position of the robot in m.
            yaw (float): Yaw of the robot in rad.
            now (float): Current time in s.
        """
        goal = VisionSnapshotAction.Goal()
        goal.command.clear_database = False  # accumulate annotations across the run
        goal.command.mask_hand = False
        # extra_models left empty to use general model for annotation

        with self._snap_lock:
            self._snapshot_in_flight = True
        self._last_snap_pose = (x, y, yaw)
        self._last_snap_time = now

        # signal operator for running snapshot
        self.annotating_pub.publish(Bool(data=True))
        self.get_logger().info(f"auto-annotate: SNAPSHOT IN PROGRESS at ({x:.2f}, {y:.2f}, {yaw:.2f} rad) - hold position.")

        send_future = self.snapshot_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_snapshot_goal)

    def _on_snapshot_goal(self, future):
        """
        Handle the goal-accepted response and chain to the result future.

        Args:
            future (Future): Future of the snapshot goal request.
        """
        try:
            handle = future.result()
        except Exception as e:
            self._clear_in_flight()
            self.get_logger().warning(f"Snapshot goal send failed: {e}")
            return
        if not handle.accepted:
            self._clear_in_flight()
            self.get_logger().warning("Snapshot goal rejected by server.")
            return
        handle.get_result_async().add_done_callback(self._on_snapshot_result)

    def _on_snapshot_result(self, future):
        """
        Log the snapshot outcome and clear the in-flight flag/operator signal.

        Args:
            future (Future): Future of the snapshot goal result.
        """
        self._clear_in_flight()
        try:
            response = future.result().result.response
        except Exception as e:
            self.get_logger().warning(f"Snapshot result failed: {e}")
            return
        if response.result != VisionSnapshotResponse.SUCCESS:
            self.get_logger().warning(f"Snapshot failed: {response.error_msg}")

    def _clear_in_flight(self):
        """Mark no snapshot in flight and publish to /arlab/movement/annotating that snapshot finished."""
        with self._snap_lock:
            self._snapshot_in_flight = False
        self.annotating_pub.publish(Bool(data=False))

    def _pose_from_odom(self, msg: Odometry) -> Tuple[float, float, float, float, float]:
        """
        Extract planar (x, y, yaw, linear_speed, abs_yaw_rate) from Odometry.

        Args:
            msg (Odometry): The odometry to extract from.

        Returns:
            Tuple:
                - float: x
                - float: y
                - float: yaw
                - float: linear speed
                - float: absolute yaw rate
        """
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        yaw_rate = abs(msg.twist.twist.angular.z)
        return p.x, p.y, yaw, speed, yaw_rate

    # move to entity
    def move_to_entity(self, entityid: int, goal_handle, publish_status) -> Tuple[int, str]:
        """
        Move to the pose of a knowledge base entity with Nav2.

        Gets the entity pose via GetPose and sends it as NavigateToPose goal. If
        `approach_distance` is > 0, a pose in front of the entity is used instead,
        see `_approach_pose`. Needs Nav2 running, see `set_nav`. Blocks until Nav2
        reports a result, see `_wait_for_nav_result`.

        Args:
            entityid (int): ID of the entity in the knowledge base.
            goal_handle: The active action goal handle.
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        if not self.nav_client.wait_for_server(timeout_sec=self.nav_server_timeout):
            return NavErr.NAV2_SERVER_UNAVAILABLE, "Nav2 action server not available"

        if not self.get_pose_client.wait_for_service(timeout_sec=self.database_timeout):
            return NavErr.DB_SERVICE_UNAVAILABLE, "GetPose service not available"

        publish_status(f"Getting pose of entity {entityid}")
        future = self.get_pose_client.call_async(GetPose.Request(entityid=entityid))
        if not self._wait_for_future(future, self.database_timeout):
            return NavErr.DB_SERVICE_UNAVAILABLE, "Timeout waiting for GetPose service"

        resp = future.result()
        if resp.result.result_type != Result.SUCCESS:
            return NavErr.DB_SERVICE_FAILED, (
                f"GetPose failed for entity {entityid} (result_type={resp.result.result_type}): {resp.result.error}"
            )

        if not resp.pose_reference_frame:
            return NavErr.DB_SERVICE_FAILED, f"GetPose returned no pose_reference_frame for entity {entityid}"

        entity_pose = PoseStamped()
        entity_pose.header.frame_id = resp.pose_reference_frame
        entity_pose.pose = resp.pose

        goal = NavigateToPose.Goal()

        # read per goal, so a `ros2 param set` takes effect without restarting the node
        approach_distance = float(self.get_parameter("approach_distance").value)
        if approach_distance > 0.0:
            goal.pose = self._approach_pose(entity_pose, approach_distance)
            if goal.pose is None:
                return NavErr.NO_APPROACH_POSE, f"No approach pose for entity {entityid}"
        else:
            goal.pose = entity_pose

        publish_status("Sending Nav2 goal.")
        send_future = self.nav_client.send_goal_async(goal)
        if not self._wait_for_future(send_future, self.nav_server_timeout):
            return NavErr.NAV2_GOAL_REJECTED, "Timeout sending goal to Nav2"

        nav_handle = send_future.result()
        if not nav_handle.accepted:
            return NavErr.NAV2_GOAL_REJECTED, "Nav2 goal rejected"

        publish_status(f"Moving to entity {entityid}")
        return self._wait_for_nav_result(nav_handle, goal_handle)

    def _wait_for_future(self, future, timeout: float) -> bool:
        """
        Block until a future is done or the timeout expires.

        Args:
            future (Future): The future to wait for.
            timeout (float): Maximum wait time in s.

        Returns:
            bool: True if the future is done, False on timeout.
        """
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        return done.wait(timeout=timeout)

    def _wait_for_nav_result(self, nav_handle, goal_handle) -> Tuple[int, str]:
        """
        Wait for the result of an accepted NavigateToPose goal.

        Checks every 0.5 s if the MovementAction goal was cancelled or the Nav2
        server is gone, so the goal cannot hang forever. A cancel is passed on to Nav2.

        Args:
            nav_handle (ClientGoalHandle): Handle of the accepted NavigateToPose goal.
            goal_handle: The active action goal handle.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        result_future = nav_handle.get_result_async()
        done = threading.Event()
        result_future.add_done_callback(lambda _: done.set())

        while not done.wait(timeout=0.5):
            if goal_handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
                return NavErr.NAV2_CANCELLED, "MovementAction goal cancelled"
            if not self.nav_client.server_is_ready():
                return NavErr.NAV2_SERVER_UNAVAILABLE, "Nav2 server not available during navigation"

        response = result_future.result()
        if response.status == GoalStatus.STATUS_SUCCEEDED:
            return NavErr.OK, "Goal reached"
        if response.status == GoalStatus.STATUS_CANCELED:
            return NavErr.NAV2_CANCELLED, "Nav2 goal cancelled"
        return NavErr.NAV2_FAILED, (
            f"Nav2 goal failed with status {response.status} (error_code={response.result.error_code}): {response.result.error_msg}"
        )

    def _approach_pose(self, entity_pose: PoseStamped, approach_distance: float) -> Optional[PoseStamped]:
        """
        Compute a pose `approach_distance` in front of the entity, facing it.

        The pose lies on the line between robot and entity. Obstacles are not
        checked, Nav2 fails if the pose is not reachable.

        Args:
            entity_pose (PoseStamped): The entity pose from the knowledge base.
            approach_distance (float): Distance of the pose from the entity in m.

        Returns:
            PoseStamped or None: The approach pose in the entity frame, None if the
                robot pose is unknown or the robot is at the entity pose.
        """
        try:
            tf = self.tf_buffer.lookup_transform(entity_pose.header.frame_id, self.robot_base_frame, rclpy.time.Time())
        except Exception as e:
            self.get_logger().error(f"Transform lookup failed: {e}")
            return None

        ex, ey = entity_pose.pose.position.x, entity_pose.pose.position.y
        dx = tf.transform.translation.x - ex
        dy = tf.transform.translation.y - ey
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            self.get_logger().info("Already at entity pose, no approach needed.")
            return None

        approach = PoseStamped()
        approach.header.frame_id = entity_pose.header.frame_id
        approach.pose.position.x = ex + dx / dist * approach_distance
        approach.pose.position.y = ey + dy / dist * approach_distance
        yaw = math.atan2(-dy, -dx)  # face entity
        approach.pose.orientation.z = math.sin(yaw / 2.0)
        approach.pose.orientation.w = math.cos(yaw / 2.0)
        return approach

    @staticmethod
    def _angle_diff(a: float, b: float) -> float:
        """
        Shortest signed difference between two angles (rad).

        Args:
            a (float): First angle in rad.
            b (float): Second angle in rad.

        Returns:
            float: Signed difference a - b in rad, in [-pi, pi].
        """
        return math.atan2(math.sin(a - b), math.cos(a - b))

    def stop_all(self):
        """
        Stop all navigation-related subprocesses.

        This shuts down SLAM Toolbox and Nav2 if they are running, and
        also stops auto-annotation if active. Used both for explicit "stop_all"
        commands and action cancellation.
        """
        self._teardown_annotation()
        with self._process_lock:
            self._slam_check_pending = False
            self._nav2_check_pending = False
            self.slam_process, _, _ = self._stop_process(self.slam_process, "SLAM Toolbox")
            self.nav_process, _, _ = self._stop_process(self.nav_process, "Nav2")
            if self.slam_process is None:
                self.slam_mode = None

    # map saving
    def save_map(self, publish_status) -> Tuple[int, str]:
        """
        Save the current map.

        Saves the map to a file using nav2_map_server's map_saver_cli.
        Optionally saves the SLAM Toolbox posegraph next to it (same path,
        needed for localization on this map) and the map to the knowledge base.
        Needs SLAM or a map server publishing /map, the posegraph needs SLAM Toolbox.
        Rejected during localization, since the localization map contains
        temporary scans and would overwrite the saved map.

        Args:
            publish_status (Callable[[str], None]): Callback to publish feedback.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        slam_running = self.slam_process is not None and self.slam_process.poll() is None
        if slam_running and self.slam_mode == "localization":
            return NavErr.MAP_SAVE_FAILED, "map_save is not allowed during localization"

        # one path for all files, so image and posegraph of the same map share a name
        map_path = self.map_path
        if self.use_timestamp:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            map_path = f"{self.map_path}_{timestamp}"

        publish_status("Saving map to file")
        err, msg = self._save_map_to_file(map_path)
        if err != NavErr.OK:
            return err, msg

        if self.save_posegraph:
            publish_status("Saving SLAM Toolbox posegraph")
            err, posegraph_msg = self._save_posegraph(map_path)
            if err != NavErr.OK:
                return err, posegraph_msg
            msg = f"{msg}; {posegraph_msg}"

        if self.save_to_database:
            publish_status("Saving map to database")
            return self._save_map_to_database()

        return NavErr.OK, msg

    def _save_map_to_file(self, map_path: str) -> Tuple[int, str]:
        """
        Save the current map to a file.

        Uses nav2_map_server's map_saver_cli to write a YAML + image file.

        Args:
            map_path (str): Path without extension.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        try:
            cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", map_path]
            env = os.environ.copy()
            workspace_setup = "/workspace/install/setup.bash"
            sourced_cmd = ["bash", "-c", f"source {workspace_setup} && {' '.join(cmd)}"]

            result = subprocess.run(sourced_cmd, capture_output=True, text=True, env=env)

            if result.returncode == 0:
                return NavErr.OK, f"Map saved to file: {map_path}"
            return NavErr.MAP_SAVE_FAILED, f"Map save failed: {result.stderr}"

        except Exception as e:
            return NavErr.MAP_SAVE_FAILED, f"Exception saving map: {e}"

    def _save_posegraph(self, map_path: str) -> Tuple[int, str]:
        """
        Save the SLAM Toolbox posegraph to file.

        Calls SLAM Toolbox's serialize_map service, which writes
        `<map_path>.posegraph` and `<map_path>.data`. SLAM Toolbox loads these
        in localization mode. Blocks up to serialize_timeout.

        Args:
            map_path (str): Absolute path without extension, SLAM Toolbox resolves relative paths from its own working directory.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        if self.serialize_client is None:
            return NavErr.POSEGRAPH_SAVE_FAILED, "Serialize client not initialized"

        if self.slam_process is None or self.slam_process.poll() is not None:
            return NavErr.POSEGRAPH_SAVE_FAILED, "SLAM Toolbox not running, start mapping before saving the posegraph"

        if not self.serialize_client.wait_for_service(timeout_sec=self.serialize_timeout):
            return NavErr.POSEGRAPH_SAVE_FAILED, f"Service {self.serialize_service} not available"

        future = self.serialize_client.call_async(SerializePoseGraph.Request(filename=map_path))

        # the executor already spins this node, so wait on an event instead of spin_until_future_complete
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())

        if not done.wait(timeout=self.serialize_timeout):
            return NavErr.POSEGRAPH_SAVE_FAILED, "Timeout waiting for posegraph serialization"

        try:
            resp = future.result()
        except Exception as e:
            return NavErr.POSEGRAPH_SAVE_FAILED, f"Posegraph serialization failed: {e}"

        if resp.result != SerializePoseGraph.Response.RESULT_SUCCESS:
            return NavErr.POSEGRAPH_SAVE_FAILED, f"Posegraph serialization failed with result {resp.result}"

        return NavErr.OK, f"Posegraph saved to file: {map_path}.posegraph"

    def _save_map_to_database(self) -> Tuple[int, str]:
        """
        Save the current map to the knowledge database.

        Sends the cached OccupancyGrid to the AddMap service. Blocks up to
        database_timeout.

        Returns:
            Tuple:
                - int: Error code (NavErr.OK on success)
                - str: Status or error message
        """
        if self.database_client is None:
            return NavErr.DB_SAVE_FAILED, "Database client not initialized"

        if self.current_map is None:
            return NavErr.DB_SAVE_FAILED, "No map received to save"

        if not self.database_client.wait_for_service(timeout_sec=self.database_timeout):
            return NavErr.DB_SERVICE_UNAVAILABLE, (f"Service {self.database_service} not available")

        req = AddMap.Request()
        req.grid = self.current_map

        future = self.database_client.call_async(req)

        # the executor already spins this node, so wait on an event instead of spin_until_future_complete
        done = threading.Event()

        def _cb(_):
            done.set()

        future.add_done_callback(_cb)

        if not done.wait(timeout=self.database_timeout):
            return NavErr.DB_SAVE_FAILED, "Timeout waiting for database response"

        try:
            resp = future.result()
        except Exception as e:
            return NavErr.DB_SAVE_FAILED, f"Database call failed: {e}"

        for ok_field in ("success", "result"):
            if hasattr(resp, ok_field) and resp.result.result_type == Result.SUCCESS:
                self.get_logger().info("Map added with id: " + str(resp.mapid))
                return NavErr.OK, "Map saved to database"

        for msg_field in ("message", "error_message", "error"):
            if hasattr(resp, msg_field):
                return (
                    NavErr.DB_SAVE_FAILED,
                    f"Database save failed: {getattr(resp, msg_field)}",
                )

        return NavErr.DB_SAVE_FAILED, "Database save failed"

    def destroy_node(self):
        """
        Shut down the orchestrator node.

        Stops all navigation-related subprocesses first, so no SLAM or Nav2
        processes outlive the node.
        """
        self.stop_all()
        super().destroy_node()


def main(args=None):
    """
    Start the navigation orchestrator node with a multi-threaded executor.

    Three threads, so a running action goal does not block the snapshot and service callbacks.
    """
    rclpy.init(args=args)
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=3)
    node = NavigationOrchestrator()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
