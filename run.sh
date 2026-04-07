#!/bin/bash
#
# PX4 VTOL Dashboard Runner
# Starts GZ standard_vtol SITL and the dashboard in one command.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f "$SCRIPT_DIR/.env" ]; then
    # shellcheck disable=SC1091
    set -a
    source "$SCRIPT_DIR/.env"
    set +a
fi

echo "========================================="
echo "  PX4 VTOL Dashboard Runner"
echo "========================================="
echo ""

DASHBOARD_HOST="${DASHBOARD_HOST:-0.0.0.0}"
DASHBOARD_PORT="${DASHBOARD_PORT:-5050}"
SITL_PROFILE="${SITL_PROFILE:-gz_standard_vtol}"
OPEN_BROWSER="${OPEN_BROWSER:-1}"
OPEN_QGC="${OPEN_QGC:-1}"

if [ -x "$SCRIPT_DIR/.venv/bin/python" ]; then
    PYTHON_BIN="$SCRIPT_DIR/.venv/bin/python"
elif command -v python3 >/dev/null 2>&1; then
    PYTHON_BIN="$(command -v python3)"
else
    echo "ERROR: python3 not found. Run ./setup.sh first."
    exit 1
fi

if ! "$PYTHON_BIN" - <<'PY' >/dev/null 2>&1
import flask, pymavlink
PY
then
    echo "ERROR: Missing Python dependencies for the dashboard."
    echo "Run: ./setup.sh"
    exit 1
fi

PX4_DIR="${PX4_DIR:-}"
if [ -z "$PX4_DIR" ]; then
    if [ -d "$HOME/PX4-Autopilot" ]; then
        PX4_DIR="$HOME/PX4-Autopilot"
    elif [ -d "/opt/PX4-Autopilot" ]; then
        PX4_DIR="/opt/PX4-Autopilot"
    fi
fi

if [ -z "$PX4_DIR" ]; then
    echo "ERROR: PX4-Autopilot not found. Install PX4 SITL first."
    echo "Hint: ./setup.sh"
    exit 1
fi

PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
if [ ! -f "$PX4_BIN" ]; then
    echo "ERROR: PX4 SITL binary not found at $PX4_BIN"
    echo "Run: cd $PX4_DIR && make px4_sitl_default"
    exit 1
fi

SITL_MANAGER="$SCRIPT_DIR/sitl_manager.sh"
PIDS=()
BROWSER_PID=""
QGC_PID=""

stop_existing_dashboard() {
    local pids=""
    pids="$(pgrep -f 'dashboard.py' || true)"
    if [ -n "$pids" ]; then
        echo "Stopping existing dashboard on port $DASHBOARD_PORT ..."
        kill $pids 2>/dev/null || true
        sleep 1
    fi
}

stop_existing_gz_server() {
    local pids=""
    pids="$(ps -ef | awk '/gz sim/ && / -r / && / -s / && !/awk/ {print $2}')"
    if [ -n "$pids" ]; then
        echo "Stopping existing Gazebo world server ..."
        kill $pids 2>/dev/null || true
        sleep 2
    fi
}

open_dashboard_browser() {
    local url="http://localhost:$DASHBOARD_PORT"
    local browser_cmd=""

    if [ "$OPEN_BROWSER" != "1" ]; then
        return 0
    fi

    for candidate in google-chrome google-chrome-stable chromium-browser chromium; do
        if command -v "$candidate" >/dev/null 2>&1; then
            browser_cmd="$candidate"
            break
        fi
    done

    (
        for _ in $(seq 1 20); do
            if curl -fsS "$url" >/dev/null 2>&1; then
                break
            fi
            sleep 1
        done

        if [ -n "$browser_cmd" ]; then
            "$browser_cmd" --new-window "$url" >/dev/null 2>&1 &
        elif command -v xdg-open >/dev/null 2>&1; then
            xdg-open "$url" >/dev/null 2>&1 &
        fi
    ) &
    BROWSER_PID=$!
}

open_qgroundcontrol() {
    local qgc_cmd=""

    if [ "$OPEN_QGC" != "1" ]; then
        echo "  QGroundControl auto-open disabled"
        return 0
    fi

    if pgrep -af 'qgroundcontrol|QGroundControl' >/dev/null 2>&1; then
        echo "  QGroundControl already running"
        return 0
    fi

    for candidate in qgroundcontrol QGroundControl; do
        if command -v "$candidate" >/dev/null 2>&1; then
            qgc_cmd="$candidate"
            break
        fi
    done

    if [ -z "$qgc_cmd" ]; then
        echo "  QGroundControl not found in PATH"
        return 0
    fi

    "$qgc_cmd" >/dev/null 2>&1 &
    QGC_PID=$!
    echo "  QGroundControl PID: $QGC_PID"
}

cleanup() {
    echo ""
    echo "Stopping services..."
    "$SITL_MANAGER" stop >/dev/null 2>&1 || true
    stop_existing_gz_server
    if [ -n "$BROWSER_PID" ]; then
        kill "$BROWSER_PID" 2>/dev/null || true
    fi
    if [ -n "$QGC_PID" ]; then
        kill "$QGC_PID" 2>/dev/null || true
    fi
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    echo "Stopped."
    exit 0
}

trap cleanup SIGINT SIGTERM

echo "[1/3] Starting PX4 GZ standard_vtol ..."
"$SITL_MANAGER" stop >/dev/null 2>&1 || true
stop_existing_gz_server
"$SITL_MANAGER" clean >/dev/null
"$SITL_MANAGER" start "$SITL_PROFILE" >/dev/null
PX4_PID="$(cat /tmp/px4_dashboard_sitl.pid)"
GZ_WORLD="${PX4_GZ_WORLD:-default}"
SIM_SPEED_FACTOR="${PX4_SIM_SPEED_FACTOR:-0.25}"
HOME_LAT="${PX4_HOME_LAT:-37.712696}"
HOME_LON="${PX4_HOME_LON:-27.302879}"
HOME_ALT="${PX4_HOME_ALT:-20}"
echo "  PID: $PX4_PID (log: /tmp/px4_sitl.log)"
echo "  Profile: $SITL_PROFILE"
echo "  Home: ($HOME_LAT, $HOME_LON, ${HOME_ALT}m)"
echo "  World: $GZ_WORLD"
echo "  Sim speed: ${SIM_SPEED_FACTOR}x"

echo "  Waiting for PX4 to initialize..."
sleep 8

if ! kill -0 "$PX4_PID" 2>/dev/null; then
    echo "ERROR: PX4 SITL failed to start. Check /tmp/px4_sitl.log"
    exit 1
fi

echo "[2/3] Starting dashboard ..."
cd "$SCRIPT_DIR"
stop_existing_dashboard
SITL_MANAGER="$SITL_MANAGER" "$PYTHON_BIN" dashboard.py --host "$DASHBOARD_HOST" --port "$DASHBOARD_PORT" --profile "$SITL_PROFILE" 2>&1 &
PIDS+=($!)
echo "  PID: ${PIDS[-1]}"

echo "  Waiting for dashboard to respond..."
open_dashboard_browser

echo "[3/3] Starting QGroundControl ..."
open_qgroundcontrol

echo ""
echo "Dashboard : http://localhost:$DASHBOARD_PORT"
echo "PX4 Log   : /tmp/px4_sitl.log"
echo ""
echo "Press Ctrl+C to stop all services."
echo ""

wait "${PIDS[0]}" 2>/dev/null
cleanup
