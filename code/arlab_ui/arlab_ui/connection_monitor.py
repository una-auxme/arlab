"""Read-only client for the external ZIRBI connection monitoring service."""

import json
import os

from PyQt6.QtCore import QObject, QTimer, QUrl, pyqtSignal
from PyQt6.QtNetwork import (
    QNetworkAccessManager,
    QNetworkReply,
    QNetworkRequest,
)


DEFAULT_STATUS_URL = "http://172.18.0.1:8083/status"
POLL_INTERVAL_MS = 3000
REQUEST_TIMEOUT_MS = 2000


class ConnectionMonitor(QObject):
    """Retrieve connection status without controlling network connections."""

    status_received = pyqtSignal(dict)
    status_unavailable = pyqtSignal(str)

    def __init__(self, parent=None, status_url=None):
        super().__init__(parent)

        self.status_url = status_url or os.environ.get(
            "ZIRBI_MONITOR_URL",
            DEFAULT_STATUS_URL,
        )

        self.network_manager = QNetworkAccessManager(self)
        self.pending_reply = None

        self.timer = QTimer(self)
        self.timer.setInterval(POLL_INTERVAL_MS)
        self.timer.timeout.connect(self.request_status)

    def start(self):
        """Start periodic status monitoring."""
        if not self.timer.isActive():
            self.timer.start()
            self.request_status()

    def stop(self):
        """Stop periodic monitoring."""
        self.timer.stop()

        if self.pending_reply is not None:
            reply = self.pending_reply
            self.pending_reply = None
            reply.abort()

    def request_status(self):
        """Request the current status asynchronously."""
        if self.pending_reply is not None:
            return

        request = QNetworkRequest(QUrl(self.status_url))
        request.setTransferTimeout(REQUEST_TIMEOUT_MS)

        reply = self.network_manager.get(request)
        self.pending_reply = reply

        reply.finished.connect(lambda: self.handle_reply(reply))

    def handle_reply(self, reply):
        """Process a completed monitoring request."""
        if reply is not self.pending_reply:
            reply.deleteLater()
            return

        self.pending_reply = None

        try:
            if reply.error() != QNetworkReply.NetworkError.NoError:
                self.status_unavailable.emit(reply.errorString())
                return

            payload = bytes(reply.readAll()).decode("utf-8")
            status = json.loads(payload)

            if not isinstance(status, dict):
                raise ValueError("Invalid monitoring response")

            if status.get("service") != "zirbi-connection-monitor":
                raise ValueError("Unexpected monitoring service")

            self.status_received.emit(status)

        except (ValueError, UnicodeError) as error:
            self.status_unavailable.emit(str(error))

        finally:
            reply.deleteLater()
