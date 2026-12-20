#!/usr/bin/env python3
"""Read-only monitoring interface for the ZIRBI display."""

import json
import os
import re
import subprocess
import threading
import time

from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tablet_telemetry import TabletTelemetry


HOST = os.environ.get("ZIRBI_MONITOR_HOST", "172.18.0.1")
PORT = 8083

WIFI_IP = os.environ.get("ZIRBI_WIFI_IP", "192.168.50.1")
GUI_PORT = 6080
VNC_PORT = 5900

POLL_INTERVAL = 2
STALE_AFTER_SECONDS = 10

STATUS_LOCK = threading.Lock()
telemetry = TabletTelemetry()

latest_status = None
last_update = None


def run_command(*args):
    """Execute a read-only system command."""
    result = subprocess.run(
        args,
        capture_output=True,
        text=True,
        check=True,
        timeout=2,
    )

    return result.stdout


def detect_network_addresses():
    """Detect USB tethering and the configured WiFi hotspot."""

    interfaces = json.loads(run_command("ip", "-4", "-j", "addr", "show"))

    usb_ip = None
    wifi_ip = None

    for interface in interfaces:
        name = interface["ifname"]

        addresses = [address["local"] for address in interface.get("addr_info", []) if address.get("scope") == "global"]

        if WIFI_IP in addresses:
            wifi_ip = WIFI_IP

        if not addresses:
            continue

        device = Path("/sys/class/net") / name

        if not (device / "device").exists():
            continue

        properties = set(
            run_command(
                "udevadm",
                "info",
                "--query=property",
                f"--path={device}",
            ).splitlines()
        )

        required = {
            "ID_BUS=usb",
            "ID_MODEL=Lenovo_Idea_Tab_Pro_Gen_2",
            "ID_NET_DRIVER=rndis_host",
        }

        if required.issubset(properties):
            usb_ip = addresses[0]

    return usb_ip, wifi_ip


def get_listeners():
    """Identify local Websockify listening sockets."""

    output = run_command(
        "ss",
        "-Hltnp",
        "( sport = :6080 )",
    )

    listeners = set()

    for line in output.splitlines():
        fields = line.split()

        if len(fields) >= 5 and '"websockify"' in line:
            listeners.add(fields[3])

    return listeners


def endpoint_available(host, listeners):
    """Check whether the local endpoint is ready."""

    if host is None:
        return False

    return f"{host}:{GUI_PORT}" in listeners or f"0.0.0.0:{GUI_PORT}" in listeners or f"*:{GUI_PORT}" in listeners


def get_active_connection(usb_ip, wifi_ip):
    """Correlate frontend and backend TCP sockets by process ID."""

    output = run_command(
        "ss",
        "-Htnp",
        "state",
        "established",
        "( sport = :6080 or dport = :5900 )",
    )

    backend_pids = set()
    frontend = {"usb": set(), "wifi": set()}
    backend_exists = False

    for line in output.splitlines():
        fields = line.split()

        if len(fields) < 4:
            continue

        local = fields[2]
        peer = fields[3]

        pids = set(re.findall(r"pid=(\d+)", line))

        if peer == f"127.0.0.1:{VNC_PORT}":
            backend_exists = True
            backend_pids.update(pids)

        if usb_ip and local == f"{usb_ip}:{GUI_PORT}":
            frontend["usb"].update(pids)

        if wifi_ip and local == f"{wifi_ip}:{GUI_PORT}":
            frontend["wifi"].update(pids)

    active = [transport for transport, pids in frontend.items() if pids & backend_pids]

    if len(active) == 1:
        return True, active[0]

    if len(active) > 1:
        return True, None

    if backend_exists:
        return None, None

    return False, "none"


def collect_status():
    """Collect the current connection state."""

    usb_ip, wifi_ip = detect_network_addresses()
    telemetry.sync([usb_ip, wifi_ip])

    listeners = get_listeners()

    vnc_connected, transport = get_active_connection(
        usb_ip,
        wifi_ip,
    )

    return {
        "selected_transport": transport,
        "vnc_connected": vnc_connected,
        "usb": {
            "available": endpoint_available(usb_ip, listeners),
            "host": usb_ip,
            "port": GUI_PORT,
        },
        "wifi": {
            "available": endpoint_available(wifi_ip, listeners),
            "host": WIFI_IP,
            "port": GUI_PORT,
        },
    }


def monitor_loop():
    """Collect status periodically without controlling connections."""

    global latest_status, last_update

    while True:
        try:
            status = collect_status()

            with STATUS_LOCK:
                latest_status = status
                last_update = time.time()

        except (
            OSError,
            subprocess.SubprocessError,
            ValueError,
        ) as error:
            print(f"Monitoring error: {error}", flush=True)

        time.sleep(POLL_INTERVAL)


def get_status():
    with STATUS_LOCK:
        status = latest_status
        updated = last_update

    age = time.time() - updated if updated is not None else None

    tablet = telemetry.snapshot()

    if status is not None:
        status = {
            **status,
            "usb": {
                **status["usb"],
                "reachable": tablet["usb"],
            },
            "wifi": {
                **status["wifi"],
                "reachable": tablet["wifi"],
            },
        }

    return {
        "service": "zirbi-connection-monitor",
        "monitoring_available": True,
        "tablet_report_status": tablet["status"],
        "client_status": ("unknown" if age is None else "stale" if age > STALE_AFTER_SECONDS else "online"),
        "last_update": (datetime.fromtimestamp(updated, timezone.utc).isoformat() if updated is not None else None),
        "age_seconds": round(age, 2) if age is not None else None,
        "connection": (status if age is not None and age <= STALE_AFTER_SECONDS else None),
    }


class MonitoringHandler(BaseHTTPRequestHandler):
    def send_json(self, data, status_code=200):
        payload = json.dumps(data).encode("utf-8")

        self.send_response(status_code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()

        self.wfile.write(payload)

    def do_GET(self):
        if self.path != "/status":
            self.send_error(404)
            return

        self.send_json(get_status())


if __name__ == "__main__":
    server = ThreadingHTTPServer(
        (HOST, PORT),
        MonitoringHandler,
    )

    threading.Thread(
        target=monitor_loop,
        daemon=True,
    ).start()

    print(
        f"ZIRBI Monitoring Service: http://{HOST}:{PORT}/status",
        flush=True,
    )

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
