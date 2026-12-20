"""Receive endpoint reachability reports from the tablet."""

import json
import threading
import time

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


PORT = 8084
STALE_AFTER = 10


class TabletTelemetry:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.updated = None
        self.servers = {}
        self.origins = set()

    def update(self, report):
        with self.lock:
            self.latest = report.copy()
            self.updated = time.monotonic()

    def snapshot(self):
        with self.lock:
            if self.updated is None:
                return {
                    "status": "unknown",
                    "usb": None,
                    "wifi": None,
                }

            if time.monotonic() - self.updated > STALE_AFTER:
                return {
                    "status": "stale",
                    "usb": None,
                    "wifi": None,
                }

            return {
                "status": "online",
                **self.latest,
            }

    def make_handler(self):
        telemetry = self

        class Handler(BaseHTTPRequestHandler):
            def setup(self):
                super().setup()
                self.connection.settimeout(3)

            def allowed_origin(self):
                origin = self.headers.get("Origin")

                with telemetry.lock:
                    return origin in telemetry.origins

            def do_POST(self):
                if self.path != "/client-status":
                    self.send_error(404)
                    return

                if not self.allowed_origin():
                    self.send_error(403)
                    return

                try:
                    length = int(self.headers.get("Content-Length", "0"))

                    if not 0 < length <= 512:
                        raise ValueError("Invalid size")

                    data = json.loads(self.rfile.read(length))

                    if not isinstance(data, dict) or type(data.get("usb")) is not bool or type(data.get("wifi")) is not bool:
                        raise ValueError("Invalid telemetry")

                except (ValueError, OSError):
                    self.send_error(400)
                    return

                telemetry.update(
                    {
                        "usb": data["usb"],
                        "wifi": data["wifi"],
                    }
                )

                self.send_response(204)
                self.send_header(
                    "Access-Control-Allow-Origin",
                    self.headers["Origin"],
                )
                self.send_header("Vary", "Origin")
                self.end_headers()

            def do_OPTIONS(self):
                if self.path != "/client-status":
                    self.send_error(404)
                    return

                if not self.allowed_origin():
                    self.send_error(403)
                    return

                self.send_response(204)
                self.send_header(
                    "Access-Control-Allow-Origin",
                    self.headers["Origin"],
                )
                self.send_header(
                    "Access-Control-Allow-Methods",
                    "POST, OPTIONS",
                )
                self.send_header(
                    "Access-Control-Allow-Headers",
                    "Content-Type",
                )
                self.send_header("Vary", "Origin")
                self.end_headers()

            def log_message(self, format, *args):
                pass

        return Handler

    def sync(self, addresses):
        """Maintain listeners on available ZIRBI interfaces."""

        desired = {address for address in addresses if address}

        with self.lock:
            self.origins.update(f"http://{address}:6080" for address in desired)

        for address in list(self.servers):
            if address not in desired:
                server = self.servers.pop(address)
                server.shutdown()
                server.server_close()

        for address in desired:
            if address in self.servers:
                continue

            try:
                server = ThreadingHTTPServer(
                    (address, PORT),
                    self.make_handler(),
                )
            except OSError as error:
                print(f"Telemetry listener: {error}", flush=True)
                continue

            self.servers[address] = server

            threading.Thread(
                target=server.serve_forever,
                kwargs={"poll_interval": 0.2},
                daemon=True,
            ).start()

            print(
                f"Tablet telemetry: http://{address}:{PORT}",
                flush=True,
            )
