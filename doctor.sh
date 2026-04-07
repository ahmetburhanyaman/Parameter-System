#!/usr/bin/env bash
#
# Quick environment validator for new machines.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f "$SCRIPT_DIR/.env" ]; then
    # shellcheck disable=SC1091
    set -a
    source "$SCRIPT_DIR/.env"
    set +a
fi

ok()   { printf "  [OK] %s\n" "$1"; }
warn() { printf "  [!] %s\n" "$1"; }
fail() { printf "  [FAIL] %s\n" "$1"; }

echo "========================================="
echo "  PX4 Dashboard Doctor"
echo "========================================="
echo ""

PYTHON_BIN="${PYTHON_BIN:-}"
if [ -z "$PYTHON_BIN" ]; then
    if [ -x "$SCRIPT_DIR/.venv/bin/python" ]; then
        PYTHON_BIN="$SCRIPT_DIR/.venv/bin/python"
    elif command -v python3 >/dev/null 2>&1; then
        PYTHON_BIN="$(command -v python3)"
    else
        PYTHON_BIN=""
    fi
fi

if [ -n "$PYTHON_BIN" ]; then
    ok "Python: $("$PYTHON_BIN" --version 2>&1)"
else
    fail "python3 not found"
fi

if [ -n "$PYTHON_BIN" ] && "$PYTHON_BIN" - <<'PY' >/dev/null 2>&1
import flask, pymavlink
PY
then
    ok "Python packages: flask + pymavlink"
else
    fail "Missing Python packages. Run ./setup.sh"
fi

PX4_DIR="${PX4_DIR:-}"
if [ -z "$PX4_DIR" ]; then
    if [ -d "$HOME/PX4-Autopilot" ]; then
        PX4_DIR="$HOME/PX4-Autopilot"
    elif [ -d "/opt/PX4-Autopilot" ]; then
        PX4_DIR="/opt/PX4-Autopilot"
    fi
fi

if [ -n "$PX4_DIR" ]; then
    ok "PX4 repo: $PX4_DIR"
    if [ -f "$PX4_DIR/build/px4_sitl_default/bin/px4" ]; then
        ok "PX4 SITL binary is built"
    else
        fail "PX4 SITL binary missing. Build: cd \"$PX4_DIR\" && make px4_sitl_default"
    fi
else
    fail "PX4 repo not found"
fi

if command -v gz >/dev/null 2>&1; then
    ok "Gazebo CLI: $(command -v gz)"
else
    warn "gz not found in PATH"
fi

if command -v curl >/dev/null 2>&1; then
    ok "curl available"
else
    warn "curl not found"
fi

if command -v google-chrome >/dev/null 2>&1 || command -v google-chrome-stable >/dev/null 2>&1 || command -v chromium-browser >/dev/null 2>&1 || command -v chromium >/dev/null 2>&1; then
    ok "Browser auto-open is available"
else
    warn "No supported browser command found for auto-open"
fi

if command -v qgroundcontrol >/dev/null 2>&1 || command -v QGroundControl >/dev/null 2>&1; then
    ok "QGroundControl launcher found"
else
    warn "QGroundControl not found in PATH"
fi

echo ""
echo "If all required items are OK, run:"
echo "  ./run.sh"
