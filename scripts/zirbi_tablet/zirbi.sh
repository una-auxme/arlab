#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

WORKER="$SCRIPT_DIR/start_zirbi_tablet.sh"
STATE_DIR="$SCRIPT_DIR/.runtime/control"

PID_FILE="$STATE_DIR/zirbi.pid"
LOG_FILE="$STATE_DIR/zirbi.log"

mkdir -p "$STATE_DIR"

CONFIG_FILE="${ZIRBI_CONFIG_FILE:-$SCRIPT_DIR/config.env}"

if [ ! -f "$CONFIG_FILE" ]; then
    CONFIG_FILE="$SCRIPT_DIR/config.env.example"
fi

set -a
source "$CONFIG_FILE"
set +a

# Prevent simultaneous lifecycle operations.
exec 9>"$STATE_DIR/lifecycle.lock"
flock -x 9

is_running() {
    [ -r "$PID_FILE" ] || return 1

    PID=$(cat "$PID_FILE")

    [[ "$PID" =~ ^[0-9]+$ ]] || return 1

    kill -0 "$PID" 2>/dev/null || return 1

    local state
    state=$(ps -p "$PID" -o stat=)

    [[ -n "$state" && "$state" != Z* ]] || return 1

    ps -p "$PID" -o args= | grep -Fq -- "$WORKER"
}

start_system() {
    if is_running; then
        echo "ZIRBI is already running (PID $PID)."
        return 0
    fi

    rm -f "$PID_FILE"

    echo "=== Starting ZIRBI ==="

    nohup bash "$WORKER" "$@" \
        > "$LOG_FILE" 2>&1 \
        < /dev/null 9>&- &

    echo "$!" > "$PID_FILE"

    sleep 2

    if is_running; then
        echo "ZIRBI startup in progress (PID $PID)."
        echo "Log: $LOG_FILE"
        echo "Use ./zirbi.sh status to check readiness."
    else
        echo "ERROR: ZIRBI failed to start." >&2
        tail -40 "$LOG_FILE" >&2
        rm -f "$PID_FILE"
        return 1
    fi
}

stop_system() {
    if ! is_running; then
        echo "ZIRBI is not running under this manager."
        rm -f "$PID_FILE"
        return 0
    fi

    echo "=== Stopping ZIRBI (PID $PID) ==="

    kill -TERM "$PID"

    for i in $(seq 1 30); do
        if ! is_running; then
            rm -f "$PID_FILE"
            echo "ZIRBI worker stopped."
            echo "Use ./zirbi.sh status to inspect remaining services."
            return 0
        fi

        sleep 1
    done

    echo "WARNING: Shutdown has not completed." >&2
    echo "Check $LOG_FILE" >&2
    return 1
}

show_status() {
    echo "=== ZIRBI System Status ==="

    if is_running; then
        echo "Manager: Running (PID $PID)"
    else
        echo "Manager: Stopped"
    fi

    echo ""
    echo "=== Observed listening ports ==="

    ss -Hltnp \
        '( sport = :5900 or sport = :6080 or sport = :8083 or sport = :8084 )' \
        || true

    echo ""
    echo "=== Connection Monitoring ==="

    if response=$(curl -fs --max-time 3 \
        "http://$ZIRBI_MONITOR_HOST:8083/status")
    then
        if ! printf '%s\n' "$response" | python3 -m json.tool; then
            echo "Monitoring Service: Invalid response"
        fi
    else
        echo "Monitoring Service: Unavailable"
    fi
}

show_logs() {
    if [ -f "$LOG_FILE" ]; then
        tail -80 "$LOG_FILE"
    else
        echo "No startup log available."
    fi

    echo ""
    echo "Individual service logs:"
    echo "  /tmp/zirbi-vnc.log"
    echo "  /tmp/zirbi-novnc-usb.log"
    echo "  /tmp/zirbi-novnc-wifi.log"
    echo "  /tmp/zirbi-monitoring.log"
}

case "${1:-status}" in
    start)
        shift
        start_system "$@"
        ;;
    stop)
        stop_system
        ;;
    restart)
        shift
        stop_system
        start_system "$@"
        ;;
    status)
        show_status
        ;;
    logs)
        show_logs
        ;;
    *)
        echo "Usage: $0 {start|stop|restart|status|logs} [options]"
        exit 1
        ;;
esac
