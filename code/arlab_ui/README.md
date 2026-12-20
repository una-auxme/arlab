# ARLab UI

This package contains UI components for the Autonomous Robotics Lab robot Zirbi.

The current focus of this package is the HRI display prototype for the robot-facing user interface. The prototype is implemented with PyQt6 and integrated as a ROS 2 Python package.

## HRI Display Prototype

The HRI display prototype supports the interaction flow for the RoboCup@Home tasks Pick and Place and Laundry. It is designed as a first ROS-integrated display layer for showing task state, speech output, interaction options and camera feedback.

The prototype currently provides:

- a home screen for selecting task modes,
- challenge-specific control screens,
- a runtime view for jury-facing task feedback,
- a developer view for debugging runtime state and ROS integration,
- live display of speech output received from ROS,
- prototype feedback from UI buttons back into ROS,
- optional live camera display from a ROS image topic,
- fallback to a local placeholder image if no camera frames are received.

The implementation is still a prototype. It is intended to support the design review and further HRI integration work, not to define the final HRI architecture.

## Package Structure

    arlab_ui/
    |-- arlab_ui/
    |   |-- __init__.py
    |   |-- zirbi_display.py
    |   |-- connection_monitor.py
    |   |-- connection_monitor_view.py
    |   `-- camera_placeholder.png
    |-- launch/
    |   `-- zirbi_display.launch.py
    |-- resource/
    |   `-- arlab_ui
    |-- package.xml
    |-- setup.cfg
    `-- setup.py

The active HRI display implementation is located in
`arlab_ui/zirbi_display.py`.

The connection monitoring client and its visualization are implemented
as separate modules to keep network diagnostics independent of the
remaining HRI display logic.

## Run

After building and sourcing the workspace:

    devbuild
    devsource

Start the display directly with:

    ros2 run arlab_ui zirbi_display

or with the launch file:

    ros2 launch arlab_ui zirbi_display.launch.py

## Tablet Connectivity

The HRI display can be accessed remotely from a Lenovo tablet using
Fully Kiosk, noVNC, Websockify, x11vnc and Xvfb.

The connectivity infrastructure is maintained outside this ROS 2
package in the separate `zirbi_connection_manager` component.

It supports automatic USB/WiFi transport selection, failover,
failback and reconnection.

The host connectivity infrastructure is managed using:

    bash scripts/zirbi_tablet/zirbi.sh start --no-password --hotspot

For architecture, startup instructions, network configuration and
connectivity validation, refer to the [Connection Manager README](../../scripts/zirbi_tablet/README.md).

## Connection Monitoring

The Maintenance section of the HRI display contains a dedicated
Connection Monitoring view.

The view provides:

- identification of the active VNC transport,
- USB endpoint availability,
- WiFi endpoint availability,
- endpoint reachability from the tablet,
- fallback readiness,
- monitoring service availability,
- freshness of host-side monitoring information,
- dynamic status descriptions.

### Component Responsibilities

| Module | Responsibility |
|---|---|
| zirbi_display.py | Maintenance navigation and view integration |
| connection_monitor.py | Asynchronous read-only HTTP client |
| connection_monitor_view.py | Visualization of connection status |
| External Connection Manager | Connection control and failover |
| External Monitoring Service | Aggregation of monitoring information |

The UI does not establish, disconnect or switch network connections.

### Monitoring Interface

Default endpoint:

    http://172.18.0.1:8083/status

The endpoint can be configured through the environment variable:

    ZIRBI_MONITOR_URL

The client uses QNetworkAccessManager for asynchronous HTTP requests.

The current polling interval is three seconds.
The request timeout is two seconds.

### Status Interpretation

| Status | Meaning |
|---|---|
| Connected | Active VNC transport |
| Standby | Endpoint available and reachable from the tablet |
| Available (unverified) | Host endpoint available, tablet reachability unknown |
| Not reachable | Client-side reachability check failed |
| Unavailable | Host endpoint unavailable |
| Unknown | Reliable monitoring information unavailable |

Host availability and tablet reachability are visualized separately.

Unknown or stale information must not be interpreted as a
confirmed connection failure.

The monitoring client does not require an additional ROS 2 topic.

## ROS Integration

### Speech Output

The display subscribes to:

    /tts_output

Expected message type:

    std_msgs/msg/String

Incoming messages are shown in the Speech Output card of the runtime view.

Example test command:

    ros2 topic pub --once /tts_output std_msgs/msg/String "{data: 'This message comes from ROS and is shown in the PyQt display.'}"

This topic is currently used to connect the display prototype to the existing speech output flow.

### UI Action Feedback

The display publishes basic UI button actions to:

    /ui_action

Message type:

    std_msgs/msg/String

Current prototype actions:

    confirm
    repeat
    cancel

Example test command:

    ros2 topic echo /ui_action std_msgs/msg/String

The /ui_action topic is a temporary prototype interface. It is useful for testing button feedback from the display, but it is not intended to be the final structured HRI feedback interface.

The final feedback interface should be aligned with the Decision Making and HRI Output structure.

### Camera Image Input

The runtime camera panel subscribes to:

    /camera_gripper/color/image_raw

Expected message type:

    sensor_msgs/msg/Image

Incoming image messages are converted with:

    cv_bridge -> QImage -> QPixmap

and rendered in the camera area of the runtime view.

If no image messages are received, the display falls back to the local placeholder image:

    camera_placeholder.png

The camera integration was tested in the development container with a laptop webcam passed through from the host system. The webcam frames were read with OpenCV, published as sensor_msgs/msg/Image on /camera_gripper/color/image_raw, and displayed live in the PyQt GUI.

Final validation with the real robot camera during task execution is still open.

## Dependencies

The display requires PyQt6, including the QtNetwork module
for asynchronous monitoring requests.

Relevant ROS runtime dependencies are declared in `package.xml`.

Current relevant ROS dependencies include:

- rclpy
- std_msgs
- sensor_msgs
- cv_bridge

The external tablet connectivity infrastructure has its own
runtime dependencies, documented in the Connection Manager README.

## Current Implementation Status

Currently implemented:

- PyQt6 display prototype,
- ROS 2 Python package structure,
- start via ros2 run,
- start via ros2 launch,
- /tts_output subscriber for speech output,
- /ui_action publisher for prototype button feedback,
- camera image subscriber for /camera_gripper/color/image_raw,
- placeholder fallback if no camera frames are received,
- runtime view with jury-facing information,
- developer view with runtime state and ROS integration information,
- Maintenance navigation and Connection Monitoring view,
- asynchronous read-only monitoring client,
- separation of HRI visualization and external connection control,
- manually validated USB/WiFi connectivity and failover.

Still open:

- final HRI Output Interface from Decision Making,
- structured UI action feedback interface beyond the temporary /ui_action topic,
- final validation with the real robot camera during task execution,
- final launch and configuration structure,
- review and cleanup before merge.

## Notes for Design Review

This prototype demonstrates that the display is no longer a standalone mockup only. It is packaged as a ROS 2 Python package and can exchange basic runtime information with ROS.

The current prototype separates:

- challenge selection,
- task control,
- runtime feedback,
- developer/debug information.

The runtime view is driven by an internal runtime state model. This model represents the kind of information that a future HRI Output Interface should provide in a structured way, for example:

- current challenge,
- current subtask,
- display text,
- speech text,
- next expected action,
- progress state,
- available user interaction buttons,
- camera feedback.

## Previous Implementations

The earlier Tkinter-based UI and associated experimental files are
not part of the current HRI display package.

The active implementation is the ROS 2 integrated PyQt6 display.

## Development Notes

This HRI display prototype was implemented by Jessica Herrmann as part of the HRI/UI work for the Autonomous Robotics Lab project.

ChatGPT 5.5 was used as a development assistant during the prototyping process, mainly for code structuring, ROS package setup, debugging and documentation support.

The code was tested manually in the ROS development container. Tested integrations include:

- starting the display through ROS 2,
- receiving /tts_output messages,
- publishing /ui_action messages,
- displaying a live camera image published on /camera_gripper/color/image_raw.


Additional manual validation on 2026-12-20 included:

- remote display access from the Lenovo tablet,
- automatic application and connection startup,
- USB-to-WiFi failover and WiFi-to-USB failback,
- recovery after temporary complete connection loss,
- host availability and tablet reachability monitoring,
- active transport visualization.

The external connectivity infrastructure remains a development
prototype. Its limitations are documented separately.
