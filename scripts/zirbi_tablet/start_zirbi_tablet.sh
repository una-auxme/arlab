#!/bin/bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Load trusted local configuration or repository defaults.
CONFIG_FILE="${ZIRBI_CONFIG_FILE:-$SCRIPT_DIR/config.env}"

if [ ! -f "$CONFIG_FILE" ]; then
    CONFIG_FILE="$SCRIPT_DIR/config.env.example"
fi

set -a
source "$CONFIG_FILE"
set +a

CONTAINER="$ZIRBI_CONTAINER"

GUI_PID_FILE="/tmp/zirbi-tablet-launch-$$.pid"

cleanup() {
    trap - EXIT INT TERM

    echo "=== Stopping ZIRBI infrastructure ==="

    if [ -n "${GUI_PID:-}" ]; then
        timeout 20s docker exec "$CONTAINER" bash -c '
            file="$1"

            if [ ! -r "$file" ]; then
                exit 0
            fi

            pid=$(cat "$file")

            if ! [[ "$pid" =~ ^[0-9]+$ ]]; then
                exit 1
            fi

            is_zirbi_launch() {
                [ -r "/proc/$pid/cmdline" ] &&
                tr "\000" " " < "/proc/$pid/cmdline" |
                    grep -Fq "ros2 launch arlab_ui zirbi_display.launch.py"
            }

            if is_zirbi_launch; then
                kill -INT "$pid" 2>/dev/null || true

                for i in $(seq 1 10); do
                    is_zirbi_launch || break
                    sleep 1
                done

                if is_zirbi_launch; then
                    kill -TERM "$pid" 2>/dev/null || true
                    sleep 2
                fi
            fi

            if is_zirbi_launch; then
                echo "WARNING: ROS launch process still running." >&2
                exit 1
            fi

            rm -f "$file"
        ' _ "$GUI_PID_FILE" ||
            echo "WARNING: Check ROS process shutdown."

        kill "$GUI_PID" 2>/dev/null || true
        wait "$GUI_PID" 2>/dev/null || true
    fi

    for pid in \
        ${WEB_PID:-} \
        ${WIFI_PID:-} \
        ${MONITOR_PID:-} \
        ${VNC_PID:-} \
        ${XVFB_PID:-}
    do
        kill "$pid" 2>/dev/null || true
    done

    echo "=== ZIRBI infrastructure shutdown requested ==="
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

NOVNC_DIR="$SCRIPT_DIR/.runtime/novnc"

if [ ! -f "$NOVNC_DIR/app/zirbi_connection_manager.js" ]; then
    echo "Preparing local noVNC runtime..."
    bash "$SCRIPT_DIR/prepare_novnc.sh"
fi
detect_usb_ip() {
    local dev props iface addr

    for dev in /sys/class/net/*; do
        props=$(udevadm info --query=property --path="$dev" 2>/dev/null) || continue

        if grep -qx 'ID_BUS=usb' <<< "$props" &&
           grep -qx 'ID_MODEL=Lenovo_Idea_Tab_Pro_Gen_2' <<< "$props" &&
           grep -qx 'ID_NET_DRIVER=rndis_host' <<< "$props"; then

            iface=$(basename "$dev")
            addr=$(ip -4 -o addr show dev "$iface" scope global |
                   awk '{print $4}' | cut -d/ -f1 | head -n 1)

            if [ -n "$addr" ]; then
                echo "$addr"
                return 0
            fi
        fi
    done

    return 1
}

IP="${ZIRBI_IP:-$(detect_usb_ip || true)}"

if [ -z "$IP" ]; then
    echo "Keine Netzwerkadresse gefunden."
    exit 1
fi

NO_PASSWORD=false
ENABLE_HOTSPOT=false
HOTSPOT_PROFILE="$ZIRBI_HOTSPOT_PROFILE"

for arg in "$@"; do
    case "$arg" in
        --no-password)
            NO_PASSWORD=true
            ;;
        --hotspot)
            ENABLE_HOTSPOT=true
            ;;
        *)
            echo "Unbekannter Parameter: $arg"
            exit 1
            ;;
    esac
done

VNC_AUTH=(-rfbauth "$HOME/.vnc/passwd")

if [ "$NO_PASSWORD" = true ]; then
    VNC_AUTH=(-nopw)
    echo "WARNUNG: Zugriff ohne VNC-Passwort!"
else
    test -r "$HOME/.vnc/passwd"
fi

if [ "$ENABLE_HOTSPOT" = true ]; then
    echo "=== ZIRBI WLAN-Hotspot aktivieren ==="
    echo "Hinweis: Bestehende WLAN-Verbindung wird möglicherweise getrennt."

    nmcli --wait 20 connection up id "$HOTSPOT_PROFILE"
fi

echo "=== Starting managed infrastructure ==="

echo "=== Docker starten ==="
docker start "$CONTAINER"

echo "=== Virtuelles Display starten ==="

if ! pgrep -f '^Xvfb :99 ' > /dev/null; then
    Xvfb :99 -screen 0 1920x1200x24 -nolisten tcp -ac \
        > /tmp/zirbi-xvfb.log 2>&1 &
    XVFB_PID=$!
fi

sleep 2

echo "=== VNC starten ==="

env -u WAYLAND_DISPLAY XDG_SESSION_TYPE=x11 DISPLAY=:99 \
    x11vnc -display :99 -rfbport 5900 -localhost -nocursor \
    "${VNC_AUTH[@]}" -forever -shared \
    > /tmp/zirbi-vnc.log 2>&1 &

VNC_PID=$!


sleep 2
kill -0 "$VNC_PID"

echo "=== Monitoring Service starten ==="

python3 "$SCRIPT_DIR/monitoring_service.py" \
    > /tmp/zirbi-monitoring.log 2>&1 &

MONITOR_PID=$!

sleep 1
if ! kill -0 "$MONITOR_PID" 2>/dev/null; then
    echo "ERROR: Monitoring Service failed to start." >&2
    tail -30 /tmp/zirbi-monitoring.log >&2
    exit 1
fi

WIFI_IP="$ZIRBI_WIFI_IP"

echo "=== noVNC USB starten ==="

websockify --web="$NOVNC_DIR" \
    "$IP:6080" 127.0.0.1:5900 \
    > /tmp/zirbi-novnc-usb.log 2>&1 &

WEB_PID=$!

sleep 2
kill -0 "$WEB_PID"

echo "=== WLAN-Endpunkt prüfen ==="

if ip -4 -o addr show | awk '{print $4}' |
    cut -d/ -f1 | grep -Fxq "$WIFI_IP"; then

    echo "=== noVNC WLAN starten ==="

    websockify --web="$NOVNC_DIR" \
        "$WIFI_IP:6080" 127.0.0.1:5900 \
        > /tmp/zirbi-novnc-wifi.log 2>&1 &

    WIFI_PID=$!

    sleep 2
    kill -0 "$WIFI_PID"

else
    echo "WARNUNG: ZIRBI WLAN-Hotspot nicht aktiv."
    echo "Betrieb zunächst ausschließlich über USB."
fi

echo ""
echo "========================================"
echo "ZIRBI TABLET GUI"
echo "========================================"
echo ""
echo "Browser-Adresse:"
URL="http://$IP:6080/vnc.html?zirbi=true&resize=scale&zirbi_rev=5&usb_host=$IP&wifi_host=$WIFI_IP"
echo "$URL"
echo ""
echo "QR-Code fuer das Tablet:"
qrencode -t ANSIUTF8 "$URL"
echo ""
echo ""
echo "========================================"


echo "=== Fully Kiosk auf Tablet starten ==="

TABLET_SERIAL="${ZIRBI_TABLET_SERIAL:-}"

if [ -n "$TABLET_SERIAL" ] &&
   command -v adb >/dev/null 2>&1 &&
   [ "$(adb -s "$TABLET_SERIAL" get-state 2>/dev/null)" = "device" ]; then

    if timeout 8s adb -s "$TABLET_SERIAL" shell monkey         -p de.ozerov.fully         -c android.intent.category.LAUNCHER 1; then

        echo "Fully Kiosk gestartet."
    else
        echo "WARNUNG: Fully Kiosk konnte nicht gestartet werden."
    fi

else
    echo "Tablet per ADB nicht erreichbar."
    echo "GUI-Infrastruktur wird trotzdem gestartet."
fi

echo "=== Starting ROS 2 GUI ==="

docker exec \
    -e DISPLAY=:99 \
    -e QT_QPA_PLATFORM=xcb \
    -e ZIRBI_MONITOR_URL="http://$ZIRBI_MONITOR_HOST:8083/status" \
    -e ZIRBI_LAUNCH_PID_FILE="$GUI_PID_FILE" \
    "$CONTAINER" \
    bash -c '
        cd /workspace
        source /workspace/env.bash
        printf "%s\n" "$$" > "$ZIRBI_LAUNCH_PID_FILE"
        exec ros2 launch arlab_ui zirbi_display.launch.py
    ' &

GUI_PID=$!

wait "$GUI_PID"
