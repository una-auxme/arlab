# ZIRBI Tablet Connectivity and Monitoring

## Functional Baseline v1.0

- Date: 2026-12-20
- Development status: Functional prototype
- Developer: Jessica Herrmann
- Project: Autonomous Robotics Lab

## 1. Purpose

This component provides the tablet connectivity infrastructure
for the ZIRBI HRI display.

It enables:

- remote access to the PyQt6-based ROS 2 display,
- automatic startup of the tablet browser,
- USB tethering as the preferred transport,
- WiFi connectivity as a fallback transport,
- automatic failover and failback,
- automatic reconnection after temporary connection loss,
- host-side endpoint availability monitoring,
- tablet-side endpoint reachability monitoring,
- identification of the active VNC transport.

The connection infrastructure operates independently of ROS 2.

The ARLab UI consumes monitoring information but does not control
network connections.

## 2. Architecture

```mermaid
flowchart TD
    T["Lenovo Tablet / Fully Kiosk"] --> CM["noVNC Connection Manager"]

    CM --> U["USB Tethering / Primary"]
    CM --> W["WiFi Hotspot / Fallback"]

    U --> WS["Websockify"]
    W --> WS
    WS --> VNC["x11vnc"]
    VNC --> X["Xvfb :99"]
    X --> UI["ARLab PyQt6 GUI / ROS 2"]

    CM -. "Reachability reports :8084" .-> M["Monitoring Service"]
    WS -. "TCP socket observation" .-> M
    U -. "Host availability" .-> M
    W -. "Host availability" .-> M

    M -. "HTTP GET :8083/status" .-> UI
```

## 3. Components

| Component | Responsibility |
|---|---|
| Fully Kiosk | Tablet browser |
| noVNC Connection Manager | Endpoint checks and transport selection |
| Websockify | WebSocket-to-VNC transport |
| x11vnc | Access to the virtual X11 display |
| Xvfb | Virtual display server |
| monitoring_service.py | Collection and aggregation of status data |
| tablet_telemetry.py | Reception of tablet reachability reports |
| ARLab UI | Read-only visualization and HRI functionality |

The connectivity infrastructure operates independently of ROS 2.
ADB is used exclusively for optional application startup on the tablet,
not for VNC transport or failover.

## 4. Development Environment

- Linux with NetworkManager
- Lenovo Idea Tab Pro
- Fully Kiosk Browser
- Docker and ROS 2 Jazzy
- PyQt6
- Xvfb
- x11vnc
- Websockify and noVNC
- Python 3
- ADB
- qrencode

## 5. Network Configuration

USB tethering is the preferred connection.

The tested USB host address is 10.78.33.26.

WiFi hotspot configuration:

| Parameter | Value |
|---|---|
| NetworkManager profile | ZIRBI-Hotspot |
| SSID | ZIRBI |
| Mode | Access Point |
| IPv4 method | shared |
| Host address | 192.168.50.1/24 |

The hotspot should be protected with appropriate WiFi authentication.

Activating the hotspot may disconnect an existing host WiFi connection.

## 6. Interfaces

| Interface | Address | Purpose |
|---|---|---|
| Xvfb | :99 | Virtual display |
| VNC | 127.0.0.1:5900 | Local VNC server |
| USB noVNC | 10.78.33.26:6080 | Primary transport |
| WiFi noVNC | 192.168.50.1:6080 | Fallback transport |
| Monitoring API | 172.18.0.1:8083/status | Read-only status retrieval |
| Tablet telemetry | ZIRBI interface address:8084/client-status | Reachability reports |

The Xvfb display resolution is 1920 x 1200 pixels.

## noVNC Runtime Preparation

The upstream noVNC library is not committed to this repository.

The tested version is noVNC 1.6.0, installed at:

    /usr/share/novnc

From the repository root, prepare the local runtime using:

    bash scripts/zirbi_tablet/prepare_novnc.sh

The preparation script:

- verifies the installed noVNC version,
- copies the upstream files into a local runtime directory,
- applies the ZIRBI-specific patches,
- installs the custom connection manager,
- retains available upstream copyright information.

The generated runtime is located at:

    scripts/zirbi_tablet/.runtime/novnc/

The runtime directory is excluded from Git.

The startup script automatically prepares the runtime if it is missing.
After changes to the noVNC patches or the custom connection manager,
rerun the preparation script while the tablet infrastructure is stopped.

An alternative upstream installation can be selected using:

    ZIRBI_NOVNC_SOURCE

The startup script also supports the environment variables:

- ZIRBI_CONTAINER
- ZIRBI_TABLET_SERIAL
- ZIRBI_IP

Network addresses used by the JavaScript connection manager
and monitoring service currently remain environment-specific.

Run the following startup commands from the repository root.

## 7. Startup and Operation

Development mode:

    bash scripts/zirbi_tablet/zirbi.sh start --no-password

USB and WiFi fallback mode:

    bash scripts/zirbi_tablet/zirbi.sh start --no-password --hotspot

The no-password option is intended for isolated development
environments only.

Fully Kiosk Start URL:

    http://10.78.33.26:6080/vnc.html?zirbi=true&resize=scale&zirbi_rev=5&usb_host=10.78.33.26&wifi_host=192.168.50.1

The start script attempts to launch Fully Kiosk automatically using
ADB if the configured tablet is connected and authorized.

Stop the managed infrastructure using:

    bash scripts/zirbi_tablet/zirbi.sh stop

The script attempts to terminate its x11vnc, Websockify and monitoring
processes on exit. Xvfb, Docker and the hotspot may remain active.

Restoration of the previous WiFi configuration is currently manual.

## 8. Connection Management

The native noVNC connection manager checks both endpoints periodically.

USB is preferred whenever reachable. WiFi is selected when USB
becomes unavailable. The manager returns to USB when possible.

Transport changes require a new WebSocket/VNC connection.
Short display interruptions may therefore occur.

The PyQt6 application runs independently of the selected transport.

## 9. Connection Monitoring

Monitoring combines three information sources:

1. Host availability: network interfaces and listening sockets.
2. Client reachability: HTTP endpoint checks from the tablet.
3. Active transport: correlation of established frontend and backend
   TCP sockets by process ID.

Tablet reports older than ten seconds are treated as stale.

The PyQt6 GUI retrieves monitoring data through a read-only HTTP API.

### Status Interpretation

| Status | Meaning |
|---|---|
| Connected | Currently used for GUI communication |
| Standby | Endpoint available and reachable from the tablet |
| Available (unverified) | Endpoint available, tablet reachability unknown |
| Not reachable | Client-side reachability check failed |
| Unavailable | Host endpoint is unavailable |
| Unknown | No reliable status information available |

HTTP endpoint reachability does not guarantee a successful future
VNC handshake.

### Monitoring API

    curl -s http://172.18.0.1:8083/status | python3 -m json.tool

Important response fields:

- monitoring_available
- client_status
- tablet_report_status
- last_update
- age_seconds
- connection.selected_transport
- connection.vnc_connected
- connection.usb.available
- connection.usb.reachable
- connection.wifi.available
- connection.wifi.reachable

The client_status field represents host monitoring freshness.
The tablet_report_status field represents tablet report freshness.

## 10. Troubleshooting

Log files:

    /tmp/zirbi-xvfb.log
    /tmp/zirbi-vnc.log
    /tmp/zirbi-novnc-usb.log
    /tmp/zirbi-novnc-wifi.log
    /tmp/zirbi-monitoring.log

Diagnostic commands:

    ip -br -4 addr
    nmcli connection show --active
    ss -Hltnp
    DISPLAY=:99 xwininfo -root -tree
    adb devices -l

When modifying JavaScript resources, update their revision parameters
to prevent outdated browser cache content.

## 11. Functional Validation

Manually tested on 2026-12-20:

| Test | Result |
|---|---|
| Automatic infrastructure startup | Passed |
| Automatic Fully Kiosk startup | Passed |
| Automatic VNC connection | Passed |
| Display scaling | Passed |
| USB priority | Passed |
| USB-to-WiFi failover | Passed |
| WiFi-to-USB failback | Passed |
| Recovery after temporary complete connection loss | Passed |
| Host availability monitoring | Passed |
| Tablet reachability monitoring | Passed |
| Active transport monitoring | Passed |
| Dynamic GUI status visualization | Passed |

Short reconnection delays and occasional page reloads were observed.

These results represent manual prototype validation and not an
automated regression test suite.

## 12. Known Limitations and Future Work

- Fixed USB and Docker gateway addresses.
- USB connection currently required during infrastructure startup.
- Tablet cold startup without USB is not yet supported reliably.
- Short display interruptions during transport changes.
- Process lifecycle management requires further improvement.
- Previous host WiFi configuration must be restored manually.
- Authentication and transport encryption require further review.
- Tablet telemetry is not yet authenticated.
- Automated regression tests are pending.
- Validation on the actual robot hardware is pending.

The current implementation is a functional development prototype,
not a production-hardened remote access infrastructure.

## 13. Development Notes

The connectivity and monitoring prototype was developed by
Jessica Herrmann as part of the ARLab HRI/UI work.

ChatGPT was used as a development assistant for architecture design,
implementation, debugging and documentation.

Upstream noVNC license notices must be retained.


## Configuration and Lifecycle Management

### Local Configuration

Create a local configuration file from the versioned template:

    cp scripts/zirbi_tablet/config.env.example scripts/zirbi_tablet/config.env

The local configuration file is excluded from Git.

Supported configuration parameters:

| Parameter | Purpose |
|---|---|
| ZIRBI_CONTAINER | ROS 2 Docker container name |
| ZIRBI_IP | Optional USB IPv4 address override |
| ZIRBI_WIFI_IP | Host WiFi hotspot address |
| ZIRBI_MONITOR_HOST | Host monitoring API address |
| ZIRBI_HOTSPOT_PROFILE | NetworkManager hotspot profile |
| ZIRBI_TABLET_SERIAL | Optional ADB device serial |

The configuration file is a trusted local shell configuration file.

The WiFi address must match the configured NetworkManager profile.

The startup script generates the browser URL using the configured
network addresses. Update the Fully Kiosk Start URL when these
addresses change.

### Lifecycle Commands

Run the following commands from the repository root:

    bash scripts/zirbi_tablet/zirbi.sh start --no-password --hotspot
    bash scripts/zirbi_tablet/zirbi.sh status
    bash scripts/zirbi_tablet/zirbi.sh logs
    bash scripts/zirbi_tablet/zirbi.sh stop
    bash scripts/zirbi_tablet/zirbi.sh restart --no-password --hotspot

The lifecycle manager starts the infrastructure in the background,
prevents duplicate managed instances and provides centralized status
and startup log access.

The underlying start_zirbi_tablet.sh script acts as the internal worker.

The stop command requests shutdown of the managed ROS 2 launch process
and the host-side services started by the worker.

Docker, an existing Xvfb instance and the WiFi hotspot are deliberately
retained.

Local runtime state and process information are stored in:

    scripts/zirbi_tablet/.runtime/control/

### Lifecycle Validation

The following operations were manually validated:

- background startup,
- automatic Fully Kiosk startup,
- host and tablet status retrieval,
- duplicate startup prevention,
- shutdown of managed network services,
- restart and centralized log retrieval.

The current implementation provides basic lifecycle management
for the development environment. Automatic service supervision
and production deployment remain future work.
