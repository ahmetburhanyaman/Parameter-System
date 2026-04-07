#!/bin/bash
set -e

PX4_HOME=/root/PX4-Autopilot

echo "========================================="
echo "  PX4 VTOL Dashboard"
echo "========================================="
echo ""

# Start PX4 SITL in background (SIH standard VTOL)
echo "[1/2] Starting PX4 SITL..."
cd "$PX4_HOME"
PX4_SYS_AUTOSTART=10043 \
PX4_SIM_MODEL=standard_vtol \
./build/px4_sitl_default/bin/px4 -d &
PX4_PID=$!

# Wait for PX4 to initialize
echo "[...] Waiting for PX4 to start..."
sleep 10

# Start dashboard
echo "[2/2] Starting dashboard..."
cd /app
python3 dashboard.py --connection udpin:0.0.0.0:14540 --profile sih_standard_vtol --host 0.0.0.0 --port 5050 &
APP_PID=$!

echo ""
echo "========================================="
echo "  Both services running!"
echo "  PX4 SITL PID: $PX4_PID"
echo "  Dashboard PID: $APP_PID"
echo ""
echo "  Open dashboard at:"
echo "    http://localhost:5050"
echo "========================================="
echo ""

# Handle shutdown
cleanup() {
    echo ""
    echo "Shutting down..."
    kill $APP_PID 2>/dev/null || true
    kill $PX4_PID 2>/dev/null || true
    wait
    echo "Done."
}

trap cleanup SIGINT SIGTERM

# Wait for either process to exit
wait -n $PX4_PID $APP_PID 2>/dev/null
cleanup
