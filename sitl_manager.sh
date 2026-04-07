#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PIDFILE="/tmp/px4_dashboard_sitl.pid"
LOGFILE="/tmp/px4_sitl.log"
GUI_PIDFILE="/tmp/px4_dashboard_gz_gui.pid"
GUI_LOGFILE="/tmp/px4_gz_gui.log"

PX4_DIR=""
if [ -d "$HOME/PX4-Autopilot" ]; then
    PX4_DIR="$HOME/PX4-Autopilot"
elif [ -d "/opt/PX4-Autopilot" ]; then
    PX4_DIR="/opt/PX4-Autopilot"
else
    echo "PX4-Autopilot not found" >&2
    exit 1
fi

PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
ROOTFS_DIR="$PX4_DIR/build/px4_sitl_default/rootfs"
AIRFRAME_SRC_DIR="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes"
AIRFRAME_BUILD_DIR="$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/airframes"
DEFAULT_HOME_LAT="37.712696"
DEFAULT_HOME_LON="27.302879"
DEFAULT_HOME_ALT="20"
DEFAULT_GZ_WORLD="default"
DEFAULT_SIM_SPEED_FACTOR="0.25"

sync_airframe_script() {
    local airframe_file="$1"
    local src="$AIRFRAME_SRC_DIR/$airframe_file"
    local dst="$AIRFRAME_BUILD_DIR/$airframe_file"
    local git_airframe_path="ROMFS/px4fmu_common/init.d-posix/airframes/$airframe_file"
    local tmp_file=""

    if [ ! -d "$AIRFRAME_BUILD_DIR" ]; then
        return 0
    fi

    tmp_file="$(mktemp)"
    if git -C "$PX4_DIR" show "HEAD:$git_airframe_path" >"$tmp_file" 2>/dev/null; then
        if [ ! -f "$dst" ] || ! cmp -s "$tmp_file" "$dst"; then
            cp "$tmp_file" "$dst"
            echo "Restored stock airframe script $airframe_file"
        fi
        rm -f "$tmp_file"
        return 0
    fi
    rm -f "$tmp_file"

    if [ -f "$src" ] && { [ ! -f "$dst" ] || ! cmp -s "$src" "$dst"; }; then
        cp "$src" "$dst"
        echo "Synced active airframe script $airframe_file from source tree"
    fi
}

is_running() {
    [ -f "$PIDFILE" ] || return 1
    local pid
    pid="$(cat "$PIDFILE")"
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}

is_gui_running() {
    [ -f "$GUI_PIDFILE" ] || return 1
    local pid
    pid="$(cat "$GUI_PIDFILE")"
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}

gz_server_pids() {
    ps -ef | awk '/gz sim/ && / -r / && / -s / && !/awk/ {print $2}'
}

stop_gz_server() {
    local pids=""
    pids="$(gz_server_pids)"
    if [ -z "$pids" ]; then
        echo "Gazebo world server not running"
        return 0
    fi

    echo "Stopping Gazebo world server ..."
    kill $pids 2>/dev/null || true

    for _ in $(seq 1 20); do
        local still_running=""
        still_running="$(gz_server_pids)"
        if [ -z "$still_running" ]; then
            break
        fi
        sleep 0.5
    done

    pids="$(gz_server_pids)"
    if [ -n "$pids" ]; then
        kill -9 $pids 2>/dev/null || true
    fi

    echo "Stopped Gazebo world server"
}

start_px4() {
    local profile="${1:-gz_standard_vtol}"
    local home_lat="${PX4_HOME_LAT:-$DEFAULT_HOME_LAT}"
    local home_lon="${PX4_HOME_LON:-$DEFAULT_HOME_LON}"
    local home_alt="${PX4_HOME_ALT:-$DEFAULT_HOME_ALT}"
    local gz_world="${PX4_GZ_WORLD:-$DEFAULT_GZ_WORLD}"
    local gz_worlds="${PX4_GZ_WORLDS:-$SCRIPT_DIR/worlds}"
    local sim_speed_factor="${PX4_SIM_SPEED_FACTOR:-$DEFAULT_SIM_SPEED_FACTOR}"
    if is_running; then
        echo "PX4 already running (pid $(cat "$PIDFILE"))"
        return 0
    fi

    cd "$PX4_DIR"
    case "$profile" in
        gz_standard_vtol)
            sync_airframe_script "4004_gz_standard_vtol"
            HEADLESS=1 \
            PX4_SYS_AUTOSTART=4004 \
            PX4_GZ_MODEL=standard_vtol \
            PX4_GZ_WORLD="$gz_world" \
            PX4_GZ_WORLDS="$gz_worlds" \
            PX4_SIM_SPEED_FACTOR="$sim_speed_factor" \
            PX4_HOME_LAT="$home_lat" \
            PX4_HOME_LON="$home_lon" \
            PX4_HOME_ALT="$home_alt" \
            "$PX4_BIN" -d >"$LOGFILE" 2>&1 &
            ;;
        sih_standard_vtol)
            sync_airframe_script "10043_sihsim_standard_vtol"
            PX4_SYS_AUTOSTART=10043 \
            PX4_SIM_MODEL=standard_vtol \
            PX4_HOME_LAT="$home_lat" \
            PX4_HOME_LON="$home_lon" \
            PX4_HOME_ALT="$home_alt" \
            "$PX4_BIN" -d >"$LOGFILE" 2>&1 &
            ;;
        *)
            echo "Unsupported SITL profile: $profile" >&2
            exit 1
            ;;
    esac

    echo $! >"$PIDFILE"
    echo "Started PX4 ($profile) pid $(cat "$PIDFILE")"
    if [ "$profile" = "gz_standard_vtol" ]; then
        echo "Gazebo world $gz_world from $gz_worlds"
        echo "Simulation speed factor $sim_speed_factor"
    fi
    echo "Home position lat=$home_lat lon=$home_lon alt=$home_alt"
}

stop_px4() {
    if ! is_running; then
        rm -f "$PIDFILE"
        echo "PX4 not running"
        return 0
    fi

    local pid
    pid="$(cat "$PIDFILE")"
    kill "$pid" 2>/dev/null || true

    for _ in $(seq 1 20); do
        if ! kill -0 "$pid" 2>/dev/null; then
            break
        fi
        sleep 0.5
    done

    if kill -0 "$pid" 2>/dev/null; then
        kill -9 "$pid" 2>/dev/null || true
    fi

    rm -f "$PIDFILE"
    echo "Stopped PX4"
}

open_gui() {
    if is_gui_running; then
        echo "Gazebo GUI already running (pid $(cat "$GUI_PIDFILE"))"
        return 0
    fi

    (
        nohup gz sim -g >"$GUI_LOGFILE" 2>&1 < /dev/null &
        echo $! >"$GUI_PIDFILE"
    ) >/dev/null 2>&1
    sleep 5
    if is_gui_running; then
        echo "Opened Gazebo GUI pid $(cat "$GUI_PIDFILE")"
        return 0
    fi

    rm -f "$GUI_PIDFILE"
    local reason=""
    if grep -q "OpenGL 3.3 is not supported" "$GUI_LOGFILE" 2>/dev/null; then
        reason="Gazebo GUI default renderer failed: OpenGL 3.3 is not available in this VM session"
    elif grep -q "failed to open llvmpipe" "$GUI_LOGFILE" 2>/dev/null; then
        reason="Gazebo GUI default renderer failed: software renderer llvmpipe is not installed"
    elif grep -q "Segmentation fault" "$GUI_LOGFILE" 2>/dev/null; then
        reason="Gazebo GUI default renderer failed: rendering backend crashed in this VM session"
    fi

    (
        nohup gz sim -g --render-engine ogre >"$GUI_LOGFILE" 2>&1 < /dev/null &
        echo $! >"$GUI_PIDFILE"
    ) >/dev/null 2>&1
    sleep 3
    if is_gui_running; then
        echo "Opened Gazebo GUI with Ogre fallback pid $(cat "$GUI_PIDFILE")"
        return 0
    fi

    rm -f "$GUI_PIDFILE"
    if [ -n "$reason" ]; then
        echo "$reason" >&2
    else
        echo "Gazebo GUI failed to start" >&2
    fi
    return 1
}

close_gui() {
    if ! is_gui_running; then
        rm -f "$GUI_PIDFILE"
        echo "Gazebo GUI not running"
        return 0
    fi

    local pid
    pid="$(cat "$GUI_PIDFILE")"
    kill "$pid" 2>/dev/null || true
    for _ in $(seq 1 20); do
        if ! kill -0 "$pid" 2>/dev/null; then
            break
        fi
        sleep 0.2
    done
    if kill -0 "$pid" 2>/dev/null; then
        kill -9 "$pid" 2>/dev/null || true
    fi
    rm -f "$GUI_PIDFILE"
    echo "Closed Gazebo GUI"
}

clean_rootfs() {
    rm -f "$ROOTFS_DIR/parameters.bson" "$ROOTFS_DIR/parameters_backup.bson" "$ROOTFS_DIR/dataman"
    echo "Cleaned PX4 SITL rootfs state"
}

full_reset() {
    local profile="${1:-gz_standard_vtol}"
    local gui_was_running=0
    if is_gui_running; then
        gui_was_running=1
        close_gui
    fi

    stop_px4
    stop_gz_server
    clean_rootfs
    start_px4 "$profile"

    if [ "$gui_was_running" -eq 1 ]; then
        sleep 2
        open_gui || true
    fi
}

case "${1:-}" in
    start)
        start_px4 "${2:-gz_standard_vtol}"
        ;;
    stop)
        stop_px4
        ;;
    restart)
        stop_px4
        start_px4 "${2:-gz_standard_vtol}"
        ;;
    full-reset)
        full_reset "${2:-gz_standard_vtol}"
        ;;
    open-gui)
        open_gui
        ;;
    close-gui)
        close_gui
        ;;
    clean)
        clean_rootfs
        ;;
    status)
        if is_running; then
            echo "running $(cat "$PIDFILE")"
        else
            echo "stopped"
            exit 1
        fi
        ;;
    gui-status)
        if is_gui_running; then
            echo "running $(cat "$GUI_PIDFILE")"
        else
            echo "stopped"
            exit 1
        fi
        ;;
    *)
        echo "Usage: $0 {start|stop|restart|full-reset|clean|status|open-gui|close-gui|gui-status} [profile]" >&2
        exit 1
        ;;
esac
