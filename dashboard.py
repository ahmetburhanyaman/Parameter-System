#!/usr/bin/env python3
"""
PX4 Parameter Sync - Dashboard

Single-entry web UI for the shared sync/runtime core.
"""

from __future__ import annotations

import argparse
import logging
import os
import queue
import threading

from flask import Flask, Response, jsonify, render_template

from param_sync import (
    DEFAULT_CONNECTION,
    DEFAULT_REFERENCE_URL,
    DEFAULT_SITL_PROFILE,
    ParamSyncApp,
    SUPPORTED_SITL_PROFILES,
)


APP_PORT = 5050


class DashboardRuntime:
    def __init__(self):
        self.log_queue = queue.Queue(maxsize=500)
        self.controller: ParamSyncApp | None = None
        self.thread: threading.Thread | None = None


runtime = DashboardRuntime()


class DashboardLogHandler(logging.Handler):
    def emit(self, record):
        try:
            runtime.log_queue.put(self.format(record), block=False)
        except queue.Full:
            pass


def configure_logging(verbose: bool = False):
    level = logging.DEBUG if verbose else logging.INFO
    formatter = logging.Formatter("%(asctime)s [%(levelname)s] %(message)s", datefmt="%H:%M:%S")

    root = logging.getLogger()
    root.setLevel(level)

    if not any(isinstance(handler, logging.StreamHandler) for handler in root.handlers):
        stream = logging.StreamHandler()
        stream.setFormatter(formatter)
        root.addHandler(stream)

    has_file_handler = any(
        isinstance(handler, logging.FileHandler)
        and getattr(handler, "baseFilename", "").endswith("param_sync.log")
        for handler in root.handlers
    )
    if not has_file_handler:
        file_handler = logging.FileHandler("param_sync.log")
        file_handler.setFormatter(formatter)
        root.addHandler(file_handler)

    if not any(isinstance(handler, DashboardLogHandler) for handler in root.handlers):
        queue_handler = DashboardLogHandler()
        queue_handler.setFormatter(formatter)
        root.addHandler(queue_handler)

    logging.getLogger("werkzeug").setLevel(logging.WARNING)


app = Flask(__name__, template_folder="templates", static_folder="static")
app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 0


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/design")
def design():
    return render_template("design.html")


@app.route("/api/state")
def api_state():
    controller = runtime.controller
    if controller is None:
        return jsonify({"px4_connected": False, "reference_reachable": False})
    return jsonify(controller.snapshot())


@app.route("/stream")
def stream():
    def generate():
        while True:
            try:
                msg = runtime.log_queue.get(timeout=1.0)
                yield f"data: {msg}\n\n"
            except queue.Empty:
                yield ": heartbeat\n\n"

    return Response(
        generate(),
        mimetype="text/event-stream",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


def _run_action(name: str, timeout: float = 180.0, cancel_sync: bool = False, **params):
    controller = runtime.controller
    if controller is None:
        return jsonify({"ok": False, "error": "Controller is not running"})
    result = controller.submit_action(name, timeout=timeout, cancel_sync=cancel_sync, **params)
    return jsonify(result)


@app.route("/api/takeoff", methods=["POST"])
def api_takeoff():
    return _run_action("takeoff", timeout=240.0)


@app.route("/api/sync/now", methods=["POST"])
def api_sync_now():
    return _run_action("sync_now", timeout=180.0)


@app.route("/api/sync/pause", methods=["POST"])
def api_sync_pause():
    controller = runtime.controller
    if controller is None:
        return jsonify({"ok": False, "error": "Controller is not running"})
    return jsonify(controller.request_auto_sync(False))


@app.route("/api/sync/resume", methods=["POST"])
def api_sync_resume():
    controller = runtime.controller
    if controller is None:
        return jsonify({"ok": False, "error": "Controller is not running"})
    return jsonify(controller.request_auto_sync(True))


@app.route("/api/safety/enable", methods=["POST"])
def api_safety_enable():
    controller = runtime.controller
    if controller is None:
        return jsonify({"ok": False, "error": "Controller is not running"})
    return jsonify(controller.request_safety_filters(True))


@app.route("/api/safety/disable", methods=["POST"])
def api_safety_disable():
    controller = runtime.controller
    if controller is None:
        return jsonify({"ok": False, "error": "Controller is not running"})
    return jsonify(controller.request_safety_filters(False))


@app.route("/api/land", methods=["POST"])
def api_land():
    return _run_action("land", timeout=30.0)


@app.route("/api/reboot", methods=["POST"])
def api_reboot():
    return _run_action("reboot", timeout=90.0)


@app.route("/api/gz/open", methods=["POST"])
def api_gz_open():
    return _run_action("open_gz_gui", timeout=20.0)


@app.route("/api/sitl/reset", methods=["POST"])
def api_sitl_reset():
    return _run_action("restart_clean", timeout=120.0)


@app.route("/api/sitl/reset-stock", methods=["POST"])
def api_sitl_reset_stock():
    return _run_action("reset_stock", timeout=120.0)


@app.route("/api/sitl/force-reset", methods=["POST"])
def api_sitl_force_reset():
    return _run_action("force_restart_clean", timeout=120.0, cancel_sync=True)


def main():
    parser = argparse.ArgumentParser(description="PX4 dashboard and case-study UI")
    parser.add_argument("--url", default=DEFAULT_REFERENCE_URL, help="Reference parameter file URL")
    parser.add_argument("--connection", default=DEFAULT_CONNECTION, help="MAVLink connection string")
    parser.add_argument(
        "--profile",
        default=DEFAULT_SITL_PROFILE,
        choices=SUPPORTED_SITL_PROFILES,
        help="SITL runtime profile",
    )
    parser.add_argument("--host", default="0.0.0.0", help="Dashboard bind host")
    parser.add_argument("--port", type=int, default=APP_PORT, help="Dashboard port")
    parser.add_argument("--verbose", "-v", action="store_true", help="Enable verbose logging")
    args = parser.parse_args()
    sitl_manager = os.environ.get("SITL_MANAGER") or None

    configure_logging(args.verbose)
    logging.info("Starting PX4 dashboard on http://%s:%d", args.host, args.port)

    runtime.controller = ParamSyncApp(
        args.url,
        args.connection,
        sim_profile=args.profile,
        sitl_manager=sitl_manager,
    )
    runtime.thread = threading.Thread(target=runtime.controller.run, daemon=True)
    runtime.thread.start()

    try:
        app.run(host=args.host, port=args.port, debug=False, threaded=True)
    finally:
        if runtime.controller is not None:
            runtime.controller.stop()


if __name__ == "__main__":
    main()
