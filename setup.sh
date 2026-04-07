#!/usr/bin/env bash
#
# Project bootstrap for a fresh developer machine.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="$SCRIPT_DIR/.venv"
REQUIREMENTS_FILE="$SCRIPT_DIR/requirements.txt"
USE_SYSTEM_PYTHON=0

ok()   { printf "  [OK] %s\n" "$1"; }
warn() { printf "  [!] %s\n" "$1"; }
fail() { printf "  [FAIL] %s\n" "$1"; }

echo "========================================="
echo "  PX4 Dashboard Setup"
echo "========================================="
echo ""

if ! command -v python3 >/dev/null 2>&1; then
    fail "python3 is required."
    echo "  Install: sudo apt install python3 python3-venv python3-pip"
    exit 1
fi

PYTHON_VERSION="$(python3 --version 2>&1)"
ok "Found $PYTHON_VERSION"

if [ -d "$VENV_DIR" ] && { [ ! -x "$VENV_DIR/bin/python" ] || ! "$VENV_DIR/bin/python" -m pip --version >/dev/null 2>&1; }; then
    warn "Removing incomplete .venv"
    rm -rf "$VENV_DIR"
fi

if [ ! -d "$VENV_DIR" ]; then
    echo "Creating virtual environment in .venv ..."
    if ! python3 -m venv "$VENV_DIR" 2>/tmp/px4_setup_venv.err; then
        rm -rf "$VENV_DIR"
        if python3 - <<'PY' >/dev/null 2>&1
import flask, pymavlink
PY
        then
            USE_SYSTEM_PYTHON=1
            warn "python3-venv is missing, but required Python packages already exist in system Python"
            warn "For a cleaner setup later, install: sudo apt install python3-venv"
        else
            fail "Unable to create .venv. Install python3-venv first."
            echo "  Suggested fix: sudo apt install python3-venv"
            echo ""
            cat /tmp/px4_setup_venv.err
            exit 1
        fi
    fi
fi

if [ "$USE_SYSTEM_PYTHON" -eq 1 ]; then
    PYTHON_BIN="$(command -v python3)"
    PIP_BIN="$(command -v pip3 || true)"
else
    PYTHON_BIN="$VENV_DIR/bin/python"
    PIP_BIN="$VENV_DIR/bin/pip"
fi

if [ "$USE_SYSTEM_PYTHON" -eq 0 ]; then
    echo "Installing Python dependencies ..."
    "$PYTHON_BIN" -m pip install --upgrade pip wheel >/dev/null
    "$PIP_BIN" install -r "$REQUIREMENTS_FILE"
    ok "Python dependencies installed"
else
    ok "Using existing system Python packages"
fi

if [ ! -f "$SCRIPT_DIR/.env" ] && [ -f "$SCRIPT_DIR/.env.example" ]; then
    cp "$SCRIPT_DIR/.env.example" "$SCRIPT_DIR/.env"
    ok "Created .env from .env.example"
else
    warn ".env already exists or .env.example missing"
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
    if [ -f "$PX4_DIR/build/px4_sitl_default/bin/px4" ]; then
        ok "PX4 SITL binary found at $PX4_DIR"
    else
        warn "PX4 repo found at $PX4_DIR but SITL binary is missing"
        echo "  Build it with:"
        echo "    cd \"$PX4_DIR\" && make px4_sitl_default"
    fi
else
    warn "PX4-Autopilot repo not found"
    echo "  Expected at ~/PX4-Autopilot or /opt/PX4-Autopilot"
    echo "  Quick install:"
    echo "    git clone --recursive https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot"
    echo "    cd ~/PX4-Autopilot"
    echo "    bash ./Tools/setup/ubuntu.sh"
    echo "    make px4_sitl_default"
fi

if command -v qgroundcontrol >/dev/null 2>&1 || command -v QGroundControl >/dev/null 2>&1; then
    ok "QGroundControl found"
else
    warn "QGroundControl not found in PATH (optional, but recommended)"
fi

echo ""
echo "Next steps:"
echo "  1. ./doctor.sh"
echo "  2. ./run.sh"
echo ""
