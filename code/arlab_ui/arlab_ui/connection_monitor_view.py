"""Read-only connection monitoring view for the ZIRBI display."""

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QVBoxLayout,
    QWidget,
)

from .connection_monitor import ConnectionMonitor


COLOR_GREEN = "#78e08f"
COLOR_RED = "#e66c78"
COLOR_GRAY = "#b7bbc2"
COLOR_YELLOW = "#f4c76b"


class ConnectionMonitorView(QWidget):
    """Visualize connection status without controlling connections."""

    def __init__(self, parent=None):
        super().__init__(parent)

        self.monitor = ConnectionMonitor(self)

        self.monitor.status_received.connect(self.update_status)
        self.monitor.status_unavailable.connect(self.show_unavailable)

        self.build_view()
        self.reset_status()

    def build_view(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(14)

        # Active connection
        active_card, active_layout = self.create_card("Active Connection")

        self.active_transport_label = QLabel("Unknown")
        self.active_transport_label.setAlignment(Qt.AlignmentFlag.AlignCenter)

        self.vnc_status_label = self.create_status_label()
        self.vnc_status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)

        active_layout.addWidget(self.active_transport_label)
        active_layout.addWidget(self.vnc_status_label)

        root.addWidget(active_card, stretch=2)

        # USB and WiFi status
        connection_row = QHBoxLayout()
        connection_row.setSpacing(14)

        usb_card, usb_layout = self.create_card("USB Tethering")

        self.usb_status_label = self.create_status_label()
        self.usb_description_label = self.create_text_label()
        self.usb_description_label.setStyleSheet("color: #b7bbc2; font-size: 15px;")
        self.usb_host_label = self.create_status_label()
        self.usb_tablet_label = self.create_status_label()
        self.usb_address_label = self.create_text_label()
        self.usb_priority_label = self.create_text_label("Primary connection")

        usb_layout.addWidget(self.usb_status_label)
        usb_layout.addWidget(self.usb_description_label)
        usb_layout.addWidget(self.usb_host_label)
        usb_layout.addWidget(self.usb_tablet_label)
        usb_layout.addWidget(self.usb_address_label)
        usb_layout.addWidget(self.usb_priority_label)
        usb_layout.addStretch()

        wifi_card, wifi_layout = self.create_card("WiFi Hotspot")

        self.wifi_status_label = self.create_status_label()
        self.wifi_description_label = self.create_text_label()
        self.wifi_description_label.setStyleSheet("color: #b7bbc2; font-size: 15px;")
        self.wifi_host_label = self.create_status_label()
        self.wifi_tablet_label = self.create_status_label()
        self.wifi_address_label = self.create_text_label()
        self.wifi_priority_label = self.create_text_label("Fallback connection")

        wifi_layout.addWidget(self.wifi_status_label)
        wifi_layout.addWidget(self.wifi_description_label)
        wifi_layout.addWidget(self.wifi_host_label)
        wifi_layout.addWidget(self.wifi_tablet_label)
        wifi_layout.addWidget(self.wifi_address_label)
        wifi_layout.addWidget(self.wifi_priority_label)
        wifi_layout.addStretch()

        connection_row.addWidget(usb_card, stretch=1)
        connection_row.addWidget(wifi_card, stretch=1)

        root.addLayout(connection_row, stretch=2)

        # Monitoring service
        service_card, service_layout = self.create_card("Monitoring Service")

        service_row = QHBoxLayout()

        self.service_status_label = self.create_status_label()
        self.client_status_label = self.create_status_label()

        service_row.addWidget(self.service_status_label, stretch=1)
        service_row.addWidget(self.client_status_label, stretch=1)

        self.last_update_label = self.create_text_label()

        service_layout.addLayout(service_row)
        service_layout.addWidget(self.last_update_label)

        root.addWidget(service_card, stretch=1)

        footer = QLabel("Read-only monitoring")
        footer.setObjectName("smallText")
        footer.setAlignment(Qt.AlignmentFlag.AlignCenter)

        root.addWidget(footer)

    @staticmethod
    def create_card(title):
        frame = QFrame()
        frame.setObjectName("debugCard")

        layout = QVBoxLayout(frame)
        layout.setContentsMargins(22, 16, 22, 16)
        layout.setSpacing(8)

        title_label = QLabel(title)
        title_label.setObjectName("debugTitle")

        layout.addWidget(title_label)

        return frame, layout

    @staticmethod
    def create_text_label(text=""):
        label = QLabel(text)
        label.setObjectName("debugText")
        label.setWordWrap(True)
        return label

    @staticmethod
    def create_status_label():
        label = QLabel()
        label.setWordWrap(True)
        return label

    @staticmethod
    def set_status(label, text, color):
        label.setText(f"\u25cf {text}")
        label.setStyleSheet(f"color: {color}; font-size: 19px; font-weight: 600;")

    def set_active_transport(self, transport):
        names = {
            "usb": "USB Tethering",
            "wifi": "WiFi Hotspot",
            "none": "No Connection",
        }

        text = names.get(transport, "Unknown")

        color = {
            "usb": COLOR_GREEN,
            "wifi": COLOR_GREEN,
            "none": COLOR_RED,
        }.get(transport, COLOR_GRAY)

        self.active_transport_label.setText(text)
        self.active_transport_label.setStyleSheet(f"color: {color}; font-size: 36px; font-weight: 700;")

    def reset_connection_status(self):
        self.set_active_transport(None)

        self.set_status(
            self.vnc_status_label,
            "VNC status unknown",
            COLOR_GRAY,
        )

        self.set_status(
            self.usb_status_label,
            "Unknown",
            COLOR_GRAY,
        )

        self.set_status(
            self.wifi_status_label,
            "Unknown",
            COLOR_GRAY,
        )

        self.usb_description_label.setText("No reliable status information available.")
        self.set_status(self.usb_host_label, "Host: Unknown", COLOR_GRAY)
        self.set_status(self.usb_tablet_label, "Tablet: Unknown", COLOR_GRAY)
        self.usb_address_label.setText("Address: Unknown")
        self.wifi_description_label.setText("No reliable status information available.")
        self.set_status(self.wifi_host_label, "Host: Unknown", COLOR_GRAY)
        self.set_status(self.wifi_tablet_label, "Tablet: Unknown", COLOR_GRAY)
        self.wifi_address_label.setText("Address: Unknown")

    def reset_status(self):
        self.reset_connection_status()

        self.set_status(
            self.service_status_label,
            "Service: Checking",
            COLOR_GRAY,
        )

        self.set_status(
            self.client_status_label,
            "Host data: Unknown",
            COLOR_GRAY,
        )

        self.last_update_label.setText("Last update: Unknown")

    def update_status(self, status):
        self.set_status(
            self.service_status_label,
            "Service: Online",
            COLOR_GREEN,
        )

        client_status = status.get("client_status", "unknown")

        client_colors = {
            "online": COLOR_GREEN,
            "stale": COLOR_YELLOW,
            "unknown": COLOR_GRAY,
        }

        self.set_status(
            self.client_status_label,
            f"Host data: {client_status.capitalize()}",
            client_colors.get(client_status, COLOR_GRAY),
        )

        last_update = status.get("last_update")

        self.last_update_label.setText(f"Last update: {last_update or 'Unknown'}")

        connection = status.get("connection")

        if client_status != "online" or not isinstance(connection, dict):
            self.reset_connection_status()
            return

        self.update_connection(connection)

    def update_connection(self, connection):
        vnc_connected = connection.get("vnc_connected")
        transport = connection.get("selected_transport")

        if vnc_connected is True:
            self.set_active_transport(transport)
            self.set_status(
                self.vnc_status_label,
                "VNC transport established",
                COLOR_GREEN,
            )
        elif vnc_connected is False:
            self.set_active_transport("none")
            self.set_status(
                self.vnc_status_label,
                "VNC disconnected",
                COLOR_RED,
            )
        else:
            self.set_active_transport(None)
            self.set_status(
                self.vnc_status_label,
                "VNC status unknown",
                COLOR_GRAY,
            )

        self.update_endpoint(
            connection.get("usb", {}),
            self.usb_status_label,
            self.usb_address_label,
            description_label=self.usb_description_label,
            host_label=self.usb_host_label,
            tablet_label=self.usb_tablet_label,
            active=vnc_connected is True and transport == "usb",
        )

        self.update_endpoint(
            connection.get("wifi", {}),
            self.wifi_status_label,
            self.wifi_address_label,
            description_label=self.wifi_description_label,
            host_label=self.wifi_host_label,
            tablet_label=self.wifi_tablet_label,
            active=vnc_connected is True and transport == "wifi",
        )

    def update_endpoint(
        self,
        endpoint,
        status_label,
        address_label,
        description_label,
        host_label,
        tablet_label,
        active=False,
    ):
        if not isinstance(endpoint, dict):
            endpoint = {}

        available = endpoint.get("available")
        reachable = endpoint.get("reachable")

        if active:
            status = "Connected"
            color = COLOR_GREEN
            description = "Currently used for GUI communication."

        elif available is False:
            status = "Unavailable"
            color = COLOR_RED
            description = "The connection endpoint is currently unavailable."

        elif available is True and reachable is True:
            status = "Standby"
            color = COLOR_YELLOW
            description = "Reachable from the tablet; available as fallback."

        elif available is True and reachable is False:
            status = "Not reachable"
            color = COLOR_RED
            description = "Endpoint available, but unreachable from the tablet."

        elif available is True:
            status = "Available (unverified)"
            color = COLOR_YELLOW
            description = "Endpoint available, but tablet reachability not confirmed."

        else:
            status = "Unknown"
            color = COLOR_GRAY
            description = "No reliable status information available."

        self.set_status(status_label, status, color)
        description_label.setText(description)

        if available is True:
            self.set_status(host_label, "Host: Available", COLOR_GREEN)
        elif available is False:
            self.set_status(host_label, "Host: Unavailable", COLOR_RED)
        else:
            self.set_status(host_label, "Host: Unknown", COLOR_GRAY)

        if reachable is True:
            self.set_status(tablet_label, "Tablet: Reachable", COLOR_GREEN)
        elif reachable is False:
            self.set_status(tablet_label, "Tablet: Not reachable", COLOR_RED)
        else:
            self.set_status(tablet_label, "Tablet: Unknown", COLOR_GRAY)

        host = endpoint.get("host")
        port = endpoint.get("port")

        if host and port:
            address_label.setText(f"Address: {host}:{port}")
        else:
            address_label.setText("Address: Unknown")

    def show_unavailable(self, error):
        self.reset_connection_status()

        self.set_status(
            self.service_status_label,
            "Service: Unavailable",
            COLOR_RED,
        )

        self.set_status(
            self.client_status_label,
            "Host data: Unknown",
            COLOR_GRAY,
        )

        self.last_update_label.setText("Last update: Unknown")
        self.service_status_label.setToolTip(error)

    def showEvent(self, event):
        super().showEvent(event)
        self.reset_status()
        self.monitor.start()

    def hideEvent(self, event):
        self.monitor.stop()
        super().hideEvent(event)
