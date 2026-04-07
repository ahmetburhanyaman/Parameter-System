#!/usr/bin/env python3
"""
PX4 Parameter Correction Software

Shared sync/runtime core for the CLI worker and the web dashboard.
"""

from __future__ import annotations

import argparse
import copy
import logging
import os
import queue
import signal
import statistics
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from collections import Counter
from dataclasses import dataclass, field

from pymavlink import mavutil

try:
    from param_map import (
        RebootDetector,
        RuntimeProfileAdapter,
        SUPPORTED_SITL_PROFILES,
        SafetyChecker,
        VersionMapper,
        detect_version,
    )
    HAS_PARAM_MAP = True
except ImportError:
    HAS_PARAM_MAP = False
    SUPPORTED_SITL_PROFILES = ["gz_standard_vtol", "sih_standard_vtol"]


# ---------------------------------------------------------------------------
# Configuration defaults
# ---------------------------------------------------------------------------
DEFAULT_REFERENCE_URL = "https://caseparams.sandbox.aviant.no/reference.params"
DEFAULT_CONNECTION = "udpin:localhost:14540"
DEFAULT_SITL_PROFILE = "gz_standard_vtol"

POLL_INTERVAL = 3.0
BATCH_SEND_DELAY = 0.003
ACK_DRAIN_TIME = 2.0
FETCH_TIMEOUT = 5
HEARTBEAT_TIMEOUT = 5.0
LANDED_STATE_FRESH_TIMEOUT = 3.0
GLOBAL_POSITION_FRESH_TIMEOUT = 3.0
FLOAT_EPSILON = 1e-6
NOISE_FLOAT_RTOL = 0.12
NOISE_INT_ATOL = 2
NOISE_SAMPLE_COUNT = 3
MAX_BLACKLIST_FAILURES = 5
VERIFY_DRAIN_TIME = 1.5
VERIFY_SEND_DELAY = 0.003
MIN_BATCH_DELAY = 0.003
MAX_BATCH_DELAY = 0.020
DEFAULT_TAKEOFF_ALT = 10.0
GROUND_SETTLE_TIME = 3.0
PREARM_STABILITY_WINDOW = 1.5
ARM_STATUSTEXT_GRACE = 1.0
POST_ARM_STABILITY_WINDOW = 1.0
ARM_HEALTH_SETTLE_TIMEOUT = 30.0
ARM_HEALTH_CLEAR_WINDOW = 3.0
ARM_HEALTH_POLL_WINDOW = 1.0
QGC_NOTIFY_ENDPOINT = "udpout:127.0.0.1:14550"
QGC_NOTIFY_FALLBACK_SYSTEM_ID = 245
QGC_NOTIFY_COMPONENT_ID = mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER
QGC_NOTIFY_HEARTBEAT_INTERVAL = 1.0
SYNC_QGC_VISIBLE_SEVERITY = mavutil.mavlink.MAV_SEVERITY_ALERT
SYNC_QGC_ERROR_SEVERITY = mavutil.mavlink.MAV_SEVERITY_CRITICAL
EVENT_DEDUPE_SECONDS = 15.0
EVENT_HISTORY_LIMIT = 80

MAV_PARAM_TYPE_INT32 = 6
MAV_PARAM_TYPE_REAL32 = 9
MAV_LANDED_STATE_ON_GROUND = 1
MAV_LANDED_STATE_IN_AIR = 2
MAV_LANDED_STATE_TAKEOFF = 3
MAV_LANDED_STATE_LANDING = 4
MAV_VTOL_STATE_UNDEFINED = 0
MAV_VTOL_STATE_TRANSITION_TO_FW = 1
MAV_VTOL_STATE_TRANSITION_TO_MC = 2
MAV_VTOL_STATE_MC = 3
MAV_VTOL_STATE_FW = 4

PX4_CUSTOM_MAIN_MODE_MANUAL = 1
PX4_CUSTOM_MAIN_MODE_ALTCTL = 2
PX4_CUSTOM_MAIN_MODE_POSCTL = 3
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_MAIN_MODE_ACRO = 5
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
PX4_CUSTOM_MAIN_MODE_STABILIZED = 7
PX4_CUSTOM_MAIN_MODE_RATTITUDE = 8
PX4_CUSTOM_MAIN_MODE_TERMINATION = 10
PX4_CUSTOM_MAIN_MODE_ALTITUDE_CRUISE = 11

PX4_CUSTOM_SUB_MODE_AUTO_READY = 1
PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF = 2
PX4_CUSTOM_SUB_MODE_AUTO_LOITER = 3
PX4_CUSTOM_SUB_MODE_AUTO_MISSION = 4
PX4_CUSTOM_SUB_MODE_AUTO_RTL = 5
PX4_CUSTOM_SUB_MODE_AUTO_LAND = 6
PX4_CUSTOM_SUB_MODE_AUTO_FOLLOW_TARGET = 8
PX4_CUSTOM_SUB_MODE_AUTO_PRECLAND = 9
PX4_CUSTOM_SUB_MODE_AUTO_VTOL_TAKEOFF = 10

MODE_NAMES = {
    PX4_CUSTOM_MAIN_MODE_MANUAL: "MANUAL",
    PX4_CUSTOM_MAIN_MODE_ALTCTL: "ALTCTL",
    PX4_CUSTOM_MAIN_MODE_POSCTL: "POSCTL",
    PX4_CUSTOM_MAIN_MODE_ACRO: "ACRO",
    PX4_CUSTOM_MAIN_MODE_OFFBOARD: "OFFBOARD",
    PX4_CUSTOM_MAIN_MODE_STABILIZED: "STABILIZED",
    PX4_CUSTOM_MAIN_MODE_RATTITUDE: "RATTITUDE",
    PX4_CUSTOM_MAIN_MODE_TERMINATION: "TERMINATION",
    PX4_CUSTOM_MAIN_MODE_ALTITUDE_CRUISE: "ALTITUDE CRUISE",
}

AUTO_SUBMODE_NAMES = {
    PX4_CUSTOM_SUB_MODE_AUTO_READY: "AUTO READY",
    PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF: "AUTO TAKEOFF",
    PX4_CUSTOM_SUB_MODE_AUTO_LOITER: "AUTO LOITER",
    PX4_CUSTOM_SUB_MODE_AUTO_MISSION: "AUTO MISSION",
    PX4_CUSTOM_SUB_MODE_AUTO_RTL: "AUTO RTL",
    PX4_CUSTOM_SUB_MODE_AUTO_LAND: "AUTO LAND",
    PX4_CUSTOM_SUB_MODE_AUTO_FOLLOW_TARGET: "AUTO FOLLOW",
    PX4_CUSTOM_SUB_MODE_AUTO_PRECLAND: "AUTO PRECLAND",
    PX4_CUSTOM_SUB_MODE_AUTO_VTOL_TAKEOFF: "AUTO VTOL TAKEOFF",
}

VTOL_LAND_MODE_SET = {"AUTO LAND"}


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------
@dataclass
class SyncResult:
    """Result of a parameter sync operation with verify details."""

    acked: int = 0
    verified: int = 0
    retry_success: int = 0
    failed: int = 0
    total: int = 0
    elapsed: float = 0.0
    batch_delay_ms: float = 5.0
    details: list = field(default_factory=list)
    cancelled: bool = False


@dataclass
class ActionRequest:
    """Thread-safe action request consumed by the app loop."""

    name: str
    params: dict = field(default_factory=dict)
    event: threading.Event = field(default_factory=threading.Event)
    result: dict | None = None


class QGCNotifier:
    """Best-effort MAVLink STATUSTEXT relay for QGroundControl."""

    def __init__(
        self,
        endpoint: str = QGC_NOTIFY_ENDPOINT,
        fallback_system_id: int = QGC_NOTIFY_FALLBACK_SYSTEM_ID,
        default_component_id: int = QGC_NOTIFY_COMPONENT_ID,
    ):
        self.endpoint = endpoint
        self.fallback_system_id = fallback_system_id
        self.default_component_id = default_component_id
        self._lock = threading.Lock()
        self._conn = None
        self._source_system_id = None
        self._source_component_id = None
        self._last_heartbeat = 0.0

    def _ensure_connection(self, system_id: int, component_id: int):
        if (
            self._conn is not None
            and self._source_system_id == system_id
            and self._source_component_id == component_id
        ):
            return

        try:
            if self._conn is not None and hasattr(self._conn, "close"):
                self._conn.close()
        except Exception:
            pass

        self._conn = mavutil.mavlink_connection(
            self.endpoint,
            source_system=system_id,
            source_component=component_id,
        )
        self._source_system_id = system_id
        self._source_component_id = component_id
        self._last_heartbeat = 0.0

    def _send_heartbeat_if_needed(self):
        now = time.time()
        if now - self._last_heartbeat < QGC_NOTIFY_HEARTBEAT_INTERVAL:
            return
        self._conn.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        )
        self._last_heartbeat = now

    def send(
        self,
        severity: int,
        text: str,
        system_id: int | None = None,
        component_id: int | None = None,
    ):
        text = (text or "").strip()
        if not text:
            return
        payload = text[:50].encode("utf-8", "replace")
        system_id = int(system_id or 0) or self.fallback_system_id
        component_id = int(component_id or 0) or self.default_component_id
        try:
            with self._lock:
                self._ensure_connection(system_id, component_id)
                self._send_heartbeat_if_needed()
                self._conn.mav.statustext_send(severity, payload)
        except Exception as exc:
            log.debug("QGC notifier send failed: %s", exc)

    def close(self):
        with self._lock:
            try:
                if self._conn is not None and hasattr(self._conn, "close"):
                    self._conn.close()
            except Exception:
                pass
            finally:
                self._conn = None
                self._source_system_id = None
                self._source_component_id = None
                self._last_heartbeat = 0.0

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


def format_param_update_message(details: list[dict], failed: int = 0) -> str:
    """Compact QGC message summarizing parameter changes."""

    changed_count = sum(
        1 for detail in details if detail.get("status") in {"acked", "verified", "retry_ok"}
    )
    if changed_count:
        return f"Params updated: {changed_count}"[:50]
    if failed:
        return f"Sync failed: {failed}"[:50]
    return "Params updated: 0"


def format_param_update_detail(details: list[dict], failed: int = 0) -> str:
    changed_names = [
        detail["name"]
        for detail in details
        if detail.get("status") in {"acked", "verified", "retry_ok"}
    ]
    if changed_names:
        preview = ", ".join(changed_names[:4])
        extra = len(changed_names) - min(len(changed_names), 4)
        suffix = f" (+{extra} more)" if extra > 0 else ""
        detail = f"Updated {preview}{suffix}."
        if failed:
            detail = f"{detail} {failed} parameter(s) still failed."
        return detail
    if failed:
        return f"{failed} parameter write(s) failed during sync."
    return "No parameter writes were needed."


def format_scoped_message(violations: list[dict]) -> str:
    """Compact QGC message summarizing reference params excluded by policy."""
    filtered = [item["name"] for item in violations if item.get("action") == "filtered"]
    if not filtered:
        return ""
    return f"Reference scoped: {len(filtered)}"[:50]


def format_scoped_detail(violations: list[dict]) -> str:
    filtered = [item["name"] for item in violations if item.get("action") == "filtered"]
    if not filtered:
        return "No reference parameters were excluded by policy."
    preview = ", ".join(filtered[:4])
    extra = len(filtered) - min(len(filtered), 4)
    suffix = f" (+{extra} more)" if extra > 0 else ""
    return f"Excluded {len(filtered)} reference parameters from sync scope. Examples: {preview}{suffix}."


def format_filtered_message(violations: list[dict]) -> str:
    """Compact QGC message summarizing changed params blocked by safety."""
    filtered = [item["name"] for item in violations if item.get("action") == "filtered"]
    if not filtered:
        return ""
    return f"Params blocked: {len(filtered)}"[:50]


def format_filtered_detail(violations: list[dict]) -> str:
    filtered = [item["name"] for item in violations if item.get("action") == "filtered"]
    if not filtered:
        return "No changed parameters were blocked."
    preview = ", ".join(filtered[:4])
    extra = len(filtered) - min(len(filtered), 4)
    suffix = f" (+{extra} more)" if extra > 0 else ""
    return f"Blocked {len(filtered)} changed parameters. Examples: {preview}{suffix}."


def format_mapping_message(stats: dict, version_chain: str) -> str:
    """Compact QGC message summarizing version mapping."""
    if not stats:
        return ""
    mapped = int(stats.get("mapped", 0))
    removed = int(stats.get("removed", 0))
    split = int(stats.get("split", 0))
    if mapped == 0 and removed == 0 and split == 0:
        return ""
    return f"Version mapped: {mapped}/{removed}/{split}"[:50]


def format_mapping_detail(stats: dict, version_chain: str) -> str:
    mapped = int(stats.get("mapped", 0))
    removed = int(stats.get("removed", 0))
    split = int(stats.get("split", 0))
    if mapped == 0 and removed == 0 and split == 0:
        return "Reference and active PX4 versions already match."
    chain = version_chain or "direct"
    return (
        f"Applied version compatibility chain {chain}. "
        f"Mapped {mapped}, removed {removed}, split {split}."
    )


def format_filtered_summary(violations: list[dict]) -> str:
    filtered = [item["name"] for item in violations if item.get("action") == "filtered"]
    if not filtered:
        return "No changed parameters were blocked"
    preview = ", ".join(filtered[:4])
    extra = len(filtered) - min(len(filtered), 4)
    suffix = f" (+{extra} more)" if extra > 0 else ""
    return f"{len(filtered)} blocked: {preview}{suffix}"


def format_scoped_summary(violations: list[dict]) -> str:
    filtered = [item["name"] for item in violations if item.get("action") == "filtered"]
    if not filtered:
        return "No reference parameters are outside the active sync scope"
    preview = ", ".join(filtered[:4])
    extra = len(filtered) - min(len(filtered), 4)
    suffix = f" (+{extra} more)" if extra > 0 else ""
    return f"{len(filtered)} scoped out: {preview}{suffix}"


FILTER_GROUP_RULES = (
    ("Airframe identity", lambda name, reason: name.startswith("SYS_") or name in {"NAV_FORCE_VT", "MIS_TAKEOFF_ALT"}),
    ("VTOL / FW / MC tuning", lambda name, reason: name.startswith(("VT_", "FW_", "MC_", "MPC_", "LNDMC_", "LNDFW_"))),
    ("Estimator", lambda name, reason: name.startswith("EKF2_")),
    ("Calibration / sensors", lambda name, reason: name.startswith(("CAL_", "SENS_"))),
    ("Battery / RC / hardware", lambda name, reason: name.startswith(("BAT", "ASPD_", "RC_", "CBRK_"))),
    ("Arming policy", lambda name, reason: name.startswith("COM_ARM_")),
)


def filtered_group_name(name: str, reason: str) -> str:
    for label, matcher in FILTER_GROUP_RULES:
        if matcher(name, reason):
            return label
    if "allowlist" in reason.lower():
        return "Server policy"
    return "Other safety rules"


def summarize_filtered_groups(violations: list[dict]) -> list[dict]:
    groups: dict[str, dict] = {}
    for item in violations:
        if item.get("action") != "filtered":
            continue
        name = item["name"]
        reason = item["reason"]
        label = filtered_group_name(name, reason)
        group = groups.setdefault(
            label,
            {"label": label, "count": 0, "examples": [], "reasons": []},
        )
        group["count"] += 1
        if name not in group["examples"] and len(group["examples"]) < 4:
            group["examples"].append(name)
        if reason not in group["reasons"] and len(group["reasons"]) < 3:
            group["reasons"].append(reason)

    ordered = []
    for label, _ in FILTER_GROUP_RULES:
        if label in groups:
            ordered.append(groups.pop(label))
    ordered.extend(sorted(groups.values(), key=lambda item: (-item["count"], item["label"])))
    return ordered


def annotate_filtered_violations(violations: list[dict]) -> list[dict]:
    annotated = []
    for item in violations:
        group = filtered_group_name(item["name"], item["reason"]) if item.get("action") == "filtered" else "Warnings"
        annotated.append({**item, "group": group})
    return annotated


# ---------------------------------------------------------------------------
# Logging setup
# ---------------------------------------------------------------------------
log = logging.getLogger("param_sync")


def setup_logging(verbose: bool = False):
    """Configure logging for standalone CLI usage."""
    level = logging.DEBUG if verbose else logging.INFO
    fmt = "%(asctime)s [%(levelname)s] %(message)s"

    root = logging.getLogger()
    root.setLevel(level)

    if not root.handlers:
        console = logging.StreamHandler()
        console.setFormatter(logging.Formatter(fmt))
        root.addHandler(console)

    has_file_handler = any(
        isinstance(handler, logging.FileHandler)
        and getattr(handler, "baseFilename", "").endswith("param_sync.log")
        for handler in root.handlers
    )
    if not has_file_handler:
        fh = logging.FileHandler("param_sync.log")
        fh.setLevel(level)
        fh.setFormatter(logging.Formatter(fmt))
        root.addHandler(fh)


# ---------------------------------------------------------------------------
# Encoding helpers for INT32 parameters
# ---------------------------------------------------------------------------
def int32_to_mavfloat(value: int) -> float:
    return struct.unpack(">f", struct.pack(">i", int(value)))[0]


def mavfloat_to_int32(value: float) -> int:
    return struct.unpack(">i", struct.pack(">f", value))[0]


def decode_param_value(msg):
    name = msg.param_id
    if isinstance(name, bytes):
        name = name.decode("utf-8")
    name = name.rstrip("\x00")
    ptype = msg.param_type
    if ptype == MAV_PARAM_TYPE_INT32:
        value = mavfloat_to_int32(msg.param_value)
    else:
        value = msg.param_value
        ptype = MAV_PARAM_TYPE_REAL32
    return name, value, ptype


def decode_px4_mode_text(custom_mode: int) -> str:
    main_mode = (int(custom_mode) >> 16) & 0xFF
    sub_mode = (int(custom_mode) >> 24) & 0xFF
    if main_mode == PX4_CUSTOM_MAIN_MODE_AUTO:
        return AUTO_SUBMODE_NAMES.get(sub_mode, "AUTO")
    return MODE_NAMES.get(main_mode, "UNKNOWN")


def command_result_text(result: int) -> str:
    return {
        0: "accepted",
        1: "temporarily_rejected",
        2: "denied",
        3: "unsupported",
        4: "failed",
        5: "in_progress",
        6: "cancelled",
        7: "command_long_only",
        8: "command_int_only",
        9: "unsupported_frame",
    }.get(int(result), f"unknown({result})")


def is_ack_success(result: int) -> bool:
    return int(result) in (
        mavutil.mavlink.MAV_RESULT_ACCEPTED,
        mavutil.mavlink.MAV_RESULT_IN_PROGRESS,
    )


def extract_statustext_text(msg) -> str:
    text = msg.text
    if isinstance(text, bytes):
        text = text.decode("utf-8", "replace")
    return text.rstrip("\x00")


def is_blocking_statustext(text: str) -> bool:
    upper = text.upper()
    patterns = (
        "PREFLIGHT FAIL",
        "ARMING DENIED",
        "ARM DENIED",
        "TAKEOFF DENIED",
        "NOT READY",
        "BATTERY UNHEALTHY",
        "UNHEALTHY",
        "UNSTABLE",
        "MISSING DATA",
        "SYSTEM HEALTH FAIL",
        "RESOLVE SYSTEM HEALTH FAILURES",
        "DISARMED BY AUTO PREFLIGHT DISARMING",
    )
    return any(pattern in upper for pattern in patterns)


# ---------------------------------------------------------------------------
# Reference parameter file manager
# ---------------------------------------------------------------------------
class ReferenceParams:
    """Fetches and parses the remote reference parameter file."""

    def __init__(self, url: str):
        self.url = url
        self._params: dict[str, tuple] = {}
        self._baseline_set = False
        self._last_fetch_ok = False

    def fetch(self) -> bool:
        raw_params = self._fetch_once()
        if raw_params is None:
            self._last_fetch_ok = False
            return False
        self._last_fetch_ok = True

        if not self._baseline_set:
            self._params = self._establish_baseline(raw_params)
            self._baseline_set = True
            log.info(
                "Reference baseline established: %d parameters (%d samples)",
                len(self._params),
                NOISE_SAMPLE_COUNT,
            )
            return True

        changed = self._detect_real_changes(raw_params)
        if changed:
            log.info("Reference file has real changes: %d parameters updated", len(changed))
            for name, value_tuple in changed.items():
                self._params[name] = value_tuple
            return True
        return False

    def _fetch_once(self) -> dict[str, tuple] | None:
        try:
            req = urllib.request.Request(self.url)
            with urllib.request.urlopen(req, timeout=FETCH_TIMEOUT) as resp:
                content = resp.read().decode("utf-8")
        except (urllib.error.URLError, OSError) as exc:
            log.warning("Failed to fetch reference file: %s", exc)
            return None
        if not content.strip():
            log.warning("Reference file is empty, ignoring")
            return None
        return self._parse(content) or None

    def _establish_baseline(self, first_sample: dict) -> dict[str, tuple]:
        samples: dict[str, list] = {
            name: [value] for name, (value, _) in first_sample.items()
        }
        types = {name: ptype for name, (_, ptype) in first_sample.items()}

        for _ in range(NOISE_SAMPLE_COUNT - 1):
            extra = self._fetch_once()
            if extra is None:
                continue
            for name, (value, ptype) in extra.items():
                if name in samples:
                    samples[name].append(value)
                else:
                    samples[name] = [value]
                    types[name] = ptype

        result = {}
        for name, values in samples.items():
            ptype = types[name]
            if ptype == MAV_PARAM_TYPE_INT32:
                baseline = Counter(int(v) for v in values).most_common(1)[0][0]
                result[name] = (baseline, ptype)
            else:
                baseline = statistics.median(values)
                result[name] = (baseline, ptype)
        return result

    def _detect_real_changes(self, new_params: dict) -> dict[str, tuple]:
        changed = {}
        for name, (new_value, new_type) in new_params.items():
            if name not in self._params:
                changed[name] = (new_value, new_type)
                continue

            old_value, _ = self._params[name]
            if new_type == MAV_PARAM_TYPE_INT32:
                if abs(int(new_value) - int(old_value)) > NOISE_INT_ATOL:
                    changed[name] = (new_value, new_type)
            else:
                denom = max(abs(old_value), 1e-9)
                if abs(new_value - old_value) / denom > NOISE_FLOAT_RTOL:
                    changed[name] = (new_value, new_type)
        return changed

    def _parse(self, content: str) -> dict[str, tuple]:
        params = {}
        for line in content.splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split("\t")
            if len(parts) < 5:
                continue
            try:
                name = parts[2].strip()
                raw_value = parts[3].strip()
                type_code = int(parts[4].strip())
                if type_code == MAV_PARAM_TYPE_INT32:
                    value = int(float(raw_value))
                elif type_code == MAV_PARAM_TYPE_REAL32:
                    value = float(raw_value)
                else:
                    value = float(raw_value)
                    type_code = MAV_PARAM_TYPE_REAL32
                params[name] = (value, type_code)
            except (ValueError, IndexError):
                continue
        return params

    @property
    def params(self) -> dict[str, tuple]:
        return self._params

    @property
    def last_fetch_ok(self) -> bool:
        return self._last_fetch_ok


# ---------------------------------------------------------------------------
# MAVLink autopilot connection manager
# ---------------------------------------------------------------------------
class AutopilotConnection:
    """Manages the MAVLink connection and vehicle state cache."""

    MESSAGE_TYPES = ["HEARTBEAT", "EXTENDED_SYS_STATE", "PARAM_VALUE", "COMMAND_ACK", "STATUSTEXT", "GLOBAL_POSITION_INT", "HOME_POSITION"]

    def __init__(self, connection_string: str):
        self.connection_string = connection_string
        self.conn = None
        self.target_system = 1
        self.target_component = 1
        self._params: dict[str, tuple] = {}
        self._landed_state = MAV_LANDED_STATE_ON_GROUND
        self._vtol_state = MAV_VTOL_STATE_UNDEFINED
        self._last_landed_state_update = 0.0
        self._last_heartbeat = 0.0
        self._last_vehicle_message = 0.0
        self._connected = False
        self._armed = False
        self._base_mode = 0
        self._custom_mode = 0
        self._system_status = 0
        self._on_ground_since = 0.0
        self._disarmed_since = 0.0
        self._command_acks: dict[int, dict] = {}
        self._last_command_ack: dict | None = None
        self._statustexts: list[dict] = []
        self._last_statustext: dict | None = None
        self._global_lat = None
        self._global_lon = None
        self._global_alt_m = None
        self._last_global_position_update = 0.0
        self._home_lat = None
        self._home_lon = None
        self._home_alt_m = None
        self._last_home_position_update = 0.0

    def reset_connection(self):
        try:
            if self.conn and hasattr(self.conn, "close"):
                self.conn.close()
        except Exception:
            pass
        self.conn = None
        self._connected = False
        self._last_heartbeat = 0.0
        self._last_landed_state_update = 0.0
        self._on_ground_since = 0.0
        self._disarmed_since = 0.0
        self._vtol_state = MAV_VTOL_STATE_UNDEFINED
        self._global_lat = None
        self._global_lon = None
        self._global_alt_m = None
        self._last_global_position_update = 0.0
        self._home_lat = None
        self._home_lon = None
        self._home_alt_m = None
        self._last_home_position_update = 0.0

    def connect(self):
        log.info("Connecting to %s ...", self.connection_string)
        self.reset_connection()
        self.conn = mavutil.mavlink_connection(self.connection_string)
        log.info("Waiting for heartbeat...")

        deadline = time.time() + 30
        while time.time() < deadline:
            self.conn.wait_heartbeat(timeout=5)
            if self.conn.target_system > 0:
                break
            log.info("Ignoring heartbeat from system 0, waiting for real system...")

        self.target_system = self.conn.target_system
        if self.target_system == 0:
            log.warning("Only received heartbeat from system 0, using it anyway")
        self.target_component = 1
        self._last_heartbeat = time.time()
        self._last_vehicle_message = self._last_heartbeat
        self._connected = True
        log.info(
            "Heartbeat received from system %d (using component %d for params)",
            self.target_system,
            self.target_component,
        )

    def _handle_message(self, msg, acked_params: dict[str, tuple] | None = None):
        msg_type = msg.get_type()
        src_system = int(getattr(msg, "get_srcSystem", lambda: 0)())
        src_component = int(getattr(msg, "get_srcComponent", lambda: 0)())
        if msg_type == "HEARTBEAT":
            if src_system != self.target_system or src_component != self.target_component:
                return
            was_armed = self._armed
            self._last_heartbeat = time.time()
            self._last_vehicle_message = self._last_heartbeat
            self._base_mode = msg.base_mode
            self._custom_mode = msg.custom_mode
            self._system_status = msg.system_status
            self._armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if self._armed:
                self._disarmed_since = 0.0
            elif was_armed or self._disarmed_since == 0.0:
                self._disarmed_since = time.time()
        elif msg_type == "EXTENDED_SYS_STATE":
            if src_system != self.target_system or src_component != self.target_component:
                return
            self._last_vehicle_message = time.time()
            previous_landed_state = self._landed_state
            self._landed_state = msg.landed_state
            self._vtol_state = int(getattr(msg, "vtol_state", MAV_VTOL_STATE_UNDEFINED))
            self._last_landed_state_update = time.time()
            if self._landed_state == MAV_LANDED_STATE_ON_GROUND:
                if previous_landed_state != MAV_LANDED_STATE_ON_GROUND or self._on_ground_since == 0.0:
                    self._on_ground_since = time.time()
            else:
                self._on_ground_since = 0.0
        elif msg_type == "PARAM_VALUE":
            if src_system != self.target_system:
                return
            self._last_vehicle_message = time.time()
            name, value, ptype = decode_param_value(msg)
            self._params[name] = (value, ptype)
            if acked_params is not None:
                acked_params[name] = (value, ptype)
        elif msg_type == "GLOBAL_POSITION_INT":
            if src_system != self.target_system:
                return
            self._last_vehicle_message = time.time()
            self._global_lat = float(msg.lat) / 1e7
            self._global_lon = float(msg.lon) / 1e7
            self._global_alt_m = float(msg.alt) / 1000.0
            self._last_global_position_update = time.time()
        elif msg_type == "HOME_POSITION":
            if src_system != self.target_system:
                return
            self._last_vehicle_message = time.time()
            self._home_lat = float(msg.latitude) / 1e7
            self._home_lon = float(msg.longitude) / 1e7
            self._home_alt_m = float(msg.altitude) / 1000.0
            self._last_home_position_update = time.time()
        elif msg_type == "COMMAND_ACK":
            if src_system != self.target_system:
                return
            self._last_vehicle_message = time.time()
            ack = {
                "command": int(msg.command),
                "result": int(msg.result),
                "result_text": command_result_text(int(msg.result)),
                "result_param1": int(getattr(msg, "result_param1", 0)),
                "result_param2": int(getattr(msg, "result_param2", 0)),
                "progress": int(getattr(msg, "progress", 0)),
                "timestamp": time.time(),
            }
            self._command_acks[int(msg.command)] = ack
            self._last_command_ack = ack
        elif msg_type == "STATUSTEXT":
            if src_system != self.target_system:
                return
            self._last_vehicle_message = time.time()
            entry = {
                "text": extract_statustext_text(msg),
                "severity": int(getattr(msg, "severity", 6)),
                "timestamp": time.time(),
            }
            self._statustexts.append(entry)
            self._statustexts = self._statustexts[-50:]
            self._last_statustext = entry

    def fetch_all_params(self, progress_callback=None) -> dict[str, tuple]:
        log.info("Requesting all parameters from autopilot...")
        self.conn.mav.param_request_list_send(self.target_system, self.target_component)

        params = {}
        expected_count = None
        deadline = time.time() + 30
        last_received = time.time()
        last_progress = 0.0

        def maybe_progress(force: bool = False):
            nonlocal last_progress
            if progress_callback is None:
                return
            now = time.time()
            if not force and (now - last_progress) < 0.25:
                return
            last_progress = now
            try:
                progress_callback()
            except Exception:
                pass

        while time.time() < deadline:
            msg = self.conn.recv_match(type=self.MESSAGE_TYPES, blocking=True, timeout=1.0)
            if msg is None:
                if expected_count and len(params) >= expected_count:
                    break
                if time.time() - last_received > 5.0:
                    break
                maybe_progress()
                continue

            self._handle_message(msg, params)
            maybe_progress()
            if msg.get_type() == "PARAM_VALUE":
                expected_count = msg.param_count
                last_received = time.time()
                if len(params) % 200 == 0:
                    log.info("  ... received %d / %s parameters", len(params), expected_count or "?")

        if expected_count and len(params) < expected_count * 0.9:
            log.warning("Only received %d/%d params, retrying request...", len(params), expected_count)
            self.conn.mav.param_request_list_send(self.target_system, self.target_component)
            retry_deadline = time.time() + 20
            last_received = time.time()
            while time.time() < retry_deadline:
                msg = self.conn.recv_match(type=self.MESSAGE_TYPES, blocking=True, timeout=1.0)
                if msg is None:
                    if len(params) >= expected_count:
                        break
                    if time.time() - last_received > 5.0:
                        break
                    maybe_progress()
                    continue
                self._handle_message(msg, params)
                maybe_progress()
                if msg.get_type() == "PARAM_VALUE":
                    last_received = time.time()

        self._params = params
        maybe_progress(force=True)
        log.info("Received %d parameters from autopilot (expected %s)", len(params), expected_count)
        return params

    def send_param_set(self, name: str, value, param_type: int):
        blocker = self.parameter_write_blocker()
        if blocker:
            raise RuntimeError(blocker)
        mav_value = int32_to_mavfloat(int(value)) if param_type == MAV_PARAM_TYPE_INT32 else float(value)
        param_id = name.encode("utf-8").ljust(16, b"\x00")
        self.conn.mav.param_set_send(
            self.target_system,
            self.target_component,
            param_id,
            mav_value,
            param_type,
        )

    def send_param_request_read(self, name: str):
        param_id = name.encode("utf-8").ljust(16, b"\x00")
        self.conn.mav.param_request_read_send(
            self.target_system,
            self.target_component,
            param_id,
            -1,
        )

    def send_command_long(self, command: int, *params) -> float:
        payload = list(params[:7])
        while len(payload) < 7:
            payload.append(0)
        sent_at = time.time()
        self.conn.mav.command_long_send(
            self.target_system,
            self.target_component,
            command,
            0,
            *payload,
        )
        return sent_at

    def drain_messages(self, duration: float, should_cancel=None) -> dict[str, tuple]:
        acked_params = {}
        deadline = time.time() + duration
        while time.time() < deadline:
            if should_cancel and should_cancel():
                break
            msg = self.conn.recv_match(type=self.MESSAGE_TYPES, blocking=True, timeout=0.2)
            if msg is None:
                continue
            self._handle_message(msg, acked_params)
        return acked_params

    def process_messages(self):
        while True:
            msg = self.conn.recv_match(type=self.MESSAGE_TYPES, blocking=False)
            if msg is None:
                break
            self._handle_message(msg)

    def wait_for_command_ack(self, command: int, sent_at: float, timeout: float = 5.0) -> dict | None:
        deadline = time.time() + timeout
        latest_in_progress = None
        while time.time() < deadline:
            ack = self._command_acks.get(int(command))
            if ack and ack["timestamp"] >= sent_at:
                if ack["result"] == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
                    latest_in_progress = ack
                else:
                    return ack
            msg = self.conn.recv_match(type=self.MESSAGE_TYPES, blocking=True, timeout=0.2)
            if msg is not None:
                self._handle_message(msg)
        return latest_in_progress

    def wait_until_armed(self, desired: bool, timeout: float = 5.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.process_messages()
            if self._armed == desired:
                return True
            time.sleep(0.1)
        return False

    def wait_for_landed_state(self, expected_states: set[int], timeout: float = 5.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.process_messages()
            if self._landed_state in expected_states:
                return True
            time.sleep(0.1)
        return False

    def wait_for_mode_text(self, expected_modes: set[str], timeout: float = 5.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.process_messages()
            if self.mode_text in expected_modes:
                return True
            time.sleep(0.1)
        return False

    def get_statustexts_since(self, since_timestamp: float) -> list[dict]:
        return [entry for entry in self._statustexts if entry["timestamp"] >= since_timestamp]

    def global_position_is_fresh(self) -> bool:
        return self._last_global_position_update > 0.0 and (time.time() - self._last_global_position_update) < GLOBAL_POSITION_FRESH_TIMEOUT

    def current_global_position(self) -> tuple[float, float, float] | None:
        if self.global_position_is_fresh() and self._global_lat is not None and self._global_lon is not None and self._global_alt_m is not None:
            return (self._global_lat, self._global_lon, self._global_alt_m)
        return None

    def home_position(self) -> tuple[float, float, float] | None:
        if self._last_home_position_update > 0.0 and self._home_lat is not None and self._home_lon is not None and self._home_alt_m is not None:
            return (self._home_lat, self._home_lon, self._home_alt_m)
        return None

    def relative_altitude_m(self) -> float | None:
        current = self.current_global_position()
        home = self.home_position()
        if current is None or home is None:
            return None
        return current[2] - home[2]

    def wait_for_relative_altitude(self, minimum_altitude_m: float, timeout: float = 5.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.process_messages()
            relative_altitude = self.relative_altitude_m()
            if relative_altitude is not None and relative_altitude >= minimum_altitude_m:
                return True
            time.sleep(0.1)
        return False

    def landed_state_confirmed(self) -> bool:
        return (time.time() - self._last_landed_state_update) < LANDED_STATE_FRESH_TIMEOUT

    def ground_settled(self) -> bool:
        return self._on_ground_since > 0.0 and (time.time() - self._on_ground_since) >= GROUND_SETTLE_TIME

    def disarmed_settled(self) -> bool:
        return not self._armed and self._disarmed_since > 0.0 and (time.time() - self._disarmed_since) >= GROUND_SETTLE_TIME

    def parameter_write_blocker(self) -> str | None:
        if not self.connected:
            return "Parameter sync is blocked because PX4 is not connected"
        if self.armed:
            return "Parameter sync is blocked while the vehicle is armed"
        if not self.landed_state_confirmed():
            return "Parameter sync is blocked until landed state is confirmed"
        if not self.is_on_ground:
            return "Parameter sync is blocked while the vehicle is airborne"
        if not self.ground_settled():
            return "Parameter sync is blocked until the vehicle has remained on the ground for 3 seconds"
        if not self.disarmed_settled():
            return "Parameter sync is blocked until the vehicle has remained disarmed for 3 seconds"
        return None

    @property
    def params(self) -> dict[str, tuple]:
        return self._params

    @property
    def is_on_ground(self) -> bool:
        return self._landed_state == MAV_LANDED_STATE_ON_GROUND

    @property
    def heartbeat_ok(self) -> bool:
        return (time.time() - max(self._last_heartbeat, self._last_vehicle_message)) < HEARTBEAT_TIMEOUT

    @property
    def connected(self) -> bool:
        return self._connected and self.heartbeat_ok

    @property
    def landed_state(self) -> int:
        return self._landed_state

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def mode_text(self) -> str:
        return decode_px4_mode_text(self._custom_mode)

    @property
    def last_command_ack(self) -> dict | None:
        return self._last_command_ack

    @property
    def last_statustext(self) -> dict | None:
        return self._last_statustext

    @property
    def vtol_state(self) -> int:
        return self._vtol_state

    def wait_for_vtol_state(self, expected_states: set[int], timeout: float = 8.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.process_messages()
            if self._vtol_state in expected_states:
                return True
            time.sleep(0.1)
        return False


# ---------------------------------------------------------------------------
# Parameter synchronizer with batch send
# ---------------------------------------------------------------------------
class ParamSynchronizer:
    """Compares reference params with autopilot and applies corrections."""

    def __init__(self, autopilot: AutopilotConnection):
        self.autopilot = autopilot
        self._missing_logged: set[str] = set()
        self._failure_count: dict[str, int] = {}
        self._blacklisted: set[str] = set()
        self._batch_delay = BATCH_SEND_DELAY

    def compute_diff(
        self,
        reference: dict[str, tuple],
        autopilot: dict[str, tuple],
    ) -> list[tuple[str, float | int, int]]:
        diff = []
        for name, (ref_value, ref_type) in reference.items():
            if name in self._blacklisted:
                continue
            if name not in autopilot:
                if name not in self._missing_logged:
                    log.warning("Param '%s' in reference but not on autopilot, skipping", name)
                    self._missing_logged.add(name)
                continue

            ap_value, _ = autopilot[name]
            if ref_type == MAV_PARAM_TYPE_INT32:
                if int(ref_value) != int(ap_value):
                    diff.append((name, ref_value, ref_type))
            elif abs(float(ref_value) - float(ap_value)) > FLOAT_EPSILON:
                diff.append((name, ref_value, ref_type))
        return diff

    def sync_batch(
        self,
        diff: list[tuple[str, float | int, int]],
        should_cancel=None,
    ) -> SyncResult:
        result = SyncResult(total=len(diff), batch_delay_ms=self._batch_delay * 1000)
        if not diff:
            return result

        start = time.time()
        for name, value, param_type in diff:
            if should_cancel and should_cancel():
                result.cancelled = True
                result.elapsed = time.time() - start
                return result
            self.autopilot.send_param_set(name, value, param_type)
            time.sleep(self._batch_delay)

        acked = self.autopilot.drain_messages(ACK_DRAIN_TIME, should_cancel=should_cancel)
        if should_cancel and should_cancel():
            result.cancelled = True
            result.elapsed = time.time() - start
            return result
        no_ack_params = []
        for name, value, param_type in diff:
            if name in acked:
                result.acked += 1
                self._failure_count.pop(name, None)
                result.details.append({
                    "name": name,
                    "status": "acked",
                    "ref_val": value,
                    "ap_val": acked[name][0],
                })
            else:
                no_ack_params.append((name, value, param_type))

        if no_ack_params:
            for name, _, _ in no_ack_params:
                if should_cancel and should_cancel():
                    result.cancelled = True
                    result.elapsed = time.time() - start
                    return result
                self.autopilot.send_param_request_read(name)
                time.sleep(VERIFY_SEND_DELAY)

            verify_responses = self.autopilot.drain_messages(
                VERIFY_DRAIN_TIME,
                should_cancel=should_cancel,
            )
            if should_cancel and should_cancel():
                result.cancelled = True
                result.elapsed = time.time() - start
                return result
            retry_needed = []
            for name, ref_value, param_type in no_ack_params:
                if name in verify_responses:
                    ap_value = verify_responses[name][0]
                    if self._values_match(ref_value, ap_value, param_type):
                        result.verified += 1
                        self._failure_count.pop(name, None)
                        result.details.append({
                            "name": name,
                            "status": "verified",
                            "ref_val": ref_value,
                            "ap_val": ap_value,
                        })
                    else:
                        retry_needed.append((name, ref_value, param_type))
                else:
                    retry_needed.append((name, ref_value, param_type))

            if retry_needed:
                for name, value, param_type in retry_needed:
                    if should_cancel and should_cancel():
                        result.cancelled = True
                        result.elapsed = time.time() - start
                        return result
                    self.autopilot.send_param_set(name, value, param_type)
                    time.sleep(self._batch_delay)

                retry_acks = self.autopilot.drain_messages(
                    ACK_DRAIN_TIME,
                    should_cancel=should_cancel,
                )
                if should_cancel and should_cancel():
                    result.cancelled = True
                    result.elapsed = time.time() - start
                    return result
                for name, value, param_type in retry_needed:
                    if name in retry_acks:
                        result.retry_success += 1
                        self._failure_count.pop(name, None)
                        result.details.append({
                            "name": name,
                            "status": "retry_ok",
                            "ref_val": value,
                            "ap_val": retry_acks[name][0],
                        })
                    else:
                        result.failed += 1
                        count = self._failure_count.get(name, 0) + 1
                        self._failure_count[name] = count
                        if count >= MAX_BLACKLIST_FAILURES:
                            self._blacklisted.add(name)
                            log.warning("Blacklisted param '%s' after %d consecutive failures", name, count)
                        result.details.append({
                            "name": name,
                            "status": "failed",
                            "ref_val": value,
                            "ap_val": None,
                        })

        if result.total > 0:
            noack_ratio = len(no_ack_params) / result.total
            if noack_ratio > 0.30:
                self._batch_delay = min(MAX_BATCH_DELAY, self._batch_delay + 0.002)
            elif noack_ratio < 0.10:
                self._batch_delay = max(MIN_BATCH_DELAY, self._batch_delay - 0.001)
            result.batch_delay_ms = self._batch_delay * 1000

        result.elapsed = time.time() - start
        return result

    @staticmethod
    def _values_match(ref_value, ap_value, param_type: int) -> bool:
        if param_type == MAV_PARAM_TYPE_INT32:
            return int(ref_value) == int(ap_value)
        return abs(float(ref_value) - float(ap_value)) < FLOAT_EPSILON


# ---------------------------------------------------------------------------
# Main application
# ---------------------------------------------------------------------------
class ParamSyncApp:
    """Main application orchestrating sync, state snapshots, and actions."""

    def __init__(
        self,
        reference_url: str,
        connection_string: str,
        sim_profile: str = DEFAULT_SITL_PROFILE,
        sitl_manager: str | None = None,
    ):
        self.reference = ReferenceParams(reference_url)
        self.autopilot = AutopilotConnection(connection_string)
        self.synchronizer = ParamSynchronizer(self.autopilot)
        self._running = True
        self._deferred_sync = False
        self._was_airborne = False
        self._on_ground_since = 0.0
        self._action_queue: queue.Queue[ActionRequest] = queue.Queue()
        self._state_lock = threading.Lock()
        self._state = self._initial_state(sim_profile)
        self._last_reference_change = 0.0
        self._ap_version = ""
        self._ref_version = ""
        self._ready_from_checks = False
        self._active_action = ""
        self._params_refresh_pending = False
        self._auto_sync_enabled = False
        self._cancel_sync_requested = False
        self._sim_profile = sim_profile
        self._sitl_manager = os.path.abspath(sitl_manager) if sitl_manager else None
        self._safety_filters_enabled = True
        self.qgc_notifier = QGCNotifier()
        self.safety = SafetyChecker(sim_profile) if HAS_PARAM_MAP else None
        self.reboot = RebootDetector() if HAS_PARAM_MAP else None
        self.profile_adapter = RuntimeProfileAdapter(sim_profile) if HAS_PARAM_MAP else None
        self._recent_events: list[dict] = []
        self._event_dedupe: dict[str, dict] = {}
        self._sync_event_cycle = 0
        self._stock_defaults_source = self._detect_stock_defaults_source()
        if self.safety:
            self._set_state(
                server_sync_policy=self._sync_policy_text(),
                local_owned_params=self.safety.local_owned_params(),
                stock_defaults_source=self._stock_defaults_source,
            )

    def _initial_state(self, sim_profile: str) -> dict:
        landing_behavior = (
            "VTOL landing uses PX4 Land Mode in multicopter mode and descends vertically at the position where Land was engaged."
            if "vtol" in sim_profile.lower()
            else "Land mode descends at the current position using PX4 auto-land logic."
        )
        return {
            "px4_connected": False,
            "px4_system_id": 0,
            "reference_reachable": False,
            "landed_state": MAV_LANDED_STATE_ON_GROUND,
            "landed_state_text": "ON_GROUND",
            "armed": False,
            "mode_text": "UNKNOWN",
            "autopilot_param_count": 0,
            "reference_param_count": 0,
            "last_diff_count": 0,
            "last_sync_time": 0.0,
            "last_sync_acked": 0,
            "last_sync_noack": 0,
            "verified_count": 0,
            "retry_success_count": 0,
            "failed_count": 0,
            "missing_params": 0,
            "blacklisted_count": 0,
            "total_syncs": 0,
            "deferred": False,
            "recent_changes": [],
            "ref_version": "",
            "ap_version": "",
            "mapped_count": 0,
            "removed_count": 0,
            "split_count": 0,
            "mapping_log": [],
            "version_chain": "",
            "safety_violations": [],
            "filtered_count": 0,
            "filtered_params": [],
            "filtered_summary": "No server parameters were filtered",
            "filtered_groups": [],
            "source_filtered_count": 0,
            "source_filtered_params": [],
            "source_filtered_summary": "No reference parameters are outside the active sync scope",
            "source_filtered_groups": [],
            "safety_filters_enabled": True,
            "server_sync_policy": "allowlist-first" if HAS_PARAM_MAP else "basic",
            "local_owned_params": SafetyChecker.local_owned_params() if HAS_PARAM_MAP else [],
            "reboot_required": False,
            "reboot_params": [],
            "sync_in_progress": False,
            "flight_action_phase": "idle",
            "flight_ready": False,
            "flight_blockers": [],
            "last_command_ack": None,
            "last_command_result": "",
            "last_statustext": "",
            "last_preflight_messages": [],
            "reconnect_pending": False,
            "sim_profile": sim_profile,
            "takeoff_altitude": DEFAULT_TAKEOFF_ALT,
            "relative_altitude_m": 0.0,
            "auto_sync_enabled": False,
            "sync_status_text": "Auto sync is paused by default. Use Sync Now when ready.",
            "takeoff_behavior": "No mission is auto-loaded. Takeoff uses PX4 multicopter takeoff behavior toward the active PX4 MIS_TAKEOFF_ALT. The dashboard does not override the stock SITL airframe defaults.",
            "landing_behavior": landing_behavior,
            "gz_gui_running": False,
            "recent_events": [],
            "event_dedupe_state": [],
            "version_summary": {
                "reference_version": "",
                "autopilot_version": "",
                "chain": "",
                "mapped_count": 0,
                "removed_count": 0,
                "split_count": 0,
                "representative_mappings": [],
            },
            "stock_defaults_source": self._stock_defaults_source if hasattr(self, "_stock_defaults_source") else "Unavailable",
            "reset_mode_text": (
                "Reset to Stock PX4 Defaults restores the stock PX4 airframe script, "
                "clears temporary SITL parameter state, restarts PX4, and respawns the vehicle on the ground."
            ),
        }

    def snapshot(self) -> dict:
        with self._state_lock:
            snapshot = copy.deepcopy(self._state)
        snapshot["recent_events"] = self._event_snapshot()
        snapshot["event_dedupe_state"] = self._dedupe_snapshot()
        return snapshot

    def _set_state(self, **kwargs):
        with self._state_lock:
            self._state.update(kwargs)

    def _notify_qgc(self, text: str, severity: int = mavutil.mavlink.MAV_SEVERITY_NOTICE):
        system_id = self.autopilot.target_system if self.autopilot.target_system > 0 else None
        self.qgc_notifier.send(severity, text, system_id=system_id)

    def _event_snapshot(self) -> list[dict]:
        return list(reversed(self._recent_events))

    def _dedupe_snapshot(self) -> list[dict]:
        now = time.time()
        items = []
        for key, payload in sorted(
            self._event_dedupe.items(),
            key=lambda item: item[1]["timestamp"],
            reverse=True,
        ):
            items.append(
                {
                    "key": key,
                    "short_text": payload["short_text"],
                    "detail": payload["detail"],
                    "last_sent_at": payload["timestamp"],
                    "age_s": round(now - payload["timestamp"], 1),
                }
            )
        return items

    def _update_event_state(self):
        self._set_state(
            recent_events=self._event_snapshot(),
            event_dedupe_state=self._dedupe_snapshot(),
        )

    def _emit_event(
        self,
        level: str,
        title: str,
        short_text: str,
        detail: str = "",
        *,
        severity: int | None = None,
        dedupe_key: str | None = None,
        qgc: bool = True,
    ) -> dict:
        now = time.time()
        severity = severity if severity is not None else (
            SYNC_QGC_ERROR_SEVERITY if level == "error" else SYNC_QGC_VISIBLE_SEVERITY
        )
        short_text = (short_text or title).strip()[:50]
        detail = (detail or "").strip()
        dedupe_key = dedupe_key or short_text
        qgc_sent = False

        if qgc:
            previous = self._event_dedupe.get(dedupe_key)
            if (
                previous is None
                or previous["short_text"] != short_text
                or previous["detail"] != detail
                or (now - previous["timestamp"]) >= EVENT_DEDUPE_SECONDS
            ):
                self._notify_qgc(short_text, severity)
                self._event_dedupe[dedupe_key] = {
                    "short_text": short_text,
                    "detail": detail,
                    "timestamp": now,
                }
                qgc_sent = True

        event = {
            "level": level,
            "title": title,
            "short_text": short_text,
            "detail": detail,
            "timestamp": now,
            "qgc_sent": qgc_sent,
        }
        self._recent_events.append(event)
        self._recent_events = self._recent_events[-EVENT_HISTORY_LIMIT:]
        self._update_event_state()
        return event

    def _next_sync_cycle(self) -> str:
        self._sync_event_cycle += 1
        return f"sync:{self._sync_event_cycle}"

    def _emit_sync_event(
        self,
        level: str,
        title: str,
        short_text: str,
        detail: str = "",
        *,
        dedupe_key: str | None = None,
    ) -> dict:
        return self._emit_event(
            level,
            title,
            short_text,
            detail,
            severity=SYNC_QGC_ERROR_SEVERITY if level == "error" else SYNC_QGC_VISIBLE_SEVERITY,
            dedupe_key=dedupe_key,
        )

    def _notify_sync_visible(self, text: str, detail: str = "", dedupe_key: str | None = None):
        self._emit_sync_event("info", text, text, detail, dedupe_key=dedupe_key)

    def _notify_sync_error(self, text: str, detail: str = "", dedupe_key: str | None = None):
        self._emit_sync_event("error", text, text, detail, dedupe_key=dedupe_key)

    def _sync_policy_text(self) -> str:
        if not self.safety:
            return "basic"
        return self.safety.server_sync_policy() if self._safety_filters_enabled else "disabled by operator"

    def request_safety_filters(self, enabled: bool) -> dict:
        self._safety_filters_enabled = bool(enabled)
        policy = self._sync_policy_text()
        if enabled:
            detail = "Allowlist-first safety filtering is enabled for future syncs."
            self._emit_sync_event("warning", "Safety filters enabled", "Safety filters enabled", detail, dedupe_key="safety-filters-enabled")
            self._set_state(
                safety_filters_enabled=True,
                server_sync_policy=policy,
                sync_status_text="Safety filters are enabled",
            )
        else:
            detail = "Safety filtering is disabled. Future syncs can write the full mapped server reference while still respecting the ground-only write gate."
            self._emit_sync_event("error", "Safety filters disabled", "Safety filters disabled", detail, dedupe_key="safety-filters-disabled")
            self._set_state(
                safety_filters_enabled=False,
                server_sync_policy=policy,
                sync_status_text="Safety filters are disabled for future syncs",
                filtered_count=0,
                filtered_params=[],
                filtered_summary="Safety filters are disabled",
                filtered_groups=[],
                source_filtered_count=0,
                source_filtered_params=[],
                source_filtered_summary="Safety filters are disabled",
                source_filtered_groups=[],
                safety_violations=[],
            )
        return {"ok": True, "safety_filters_enabled": enabled, "server_sync_policy": policy}

    def _detect_stock_defaults_source(self) -> str:
        airframe = "4004_gz_standard_vtol" if self._sim_profile == "gz_standard_vtol" else "10043_sihsim_standard_vtol"
        relative = os.path.join("ROMFS", "px4fmu_common", "init.d-posix", "airframes", airframe)
        candidates = [
            os.path.expanduser("~/PX4-Autopilot"),
            "/opt/PX4-Autopilot",
        ]
        for candidate in candidates:
            if not os.path.isdir(candidate):
                continue
            try:
                result = subprocess.run(
                    ["git", "-C", candidate, "cat-file", "-e", f"HEAD:{relative}"],
                    capture_output=True,
                    text=True,
                    timeout=5,
                    check=False,
                )
                if result.returncode == 0:
                    return "PX4 git HEAD"
            except Exception:
                pass
            if os.path.exists(os.path.join(candidate, relative)):
                return "PX4 source tree"
        return "Unavailable"

    def _sync_cancelled(self) -> bool:
        return self._cancel_sync_requested or not self._running

    def _set_auto_sync_enabled(self, enabled: bool, reason: str = ""):
        self._auto_sync_enabled = enabled
        self._cancel_sync_requested = not enabled
        if enabled:
            status_text = "Auto sync is enabled"
        else:
            status_text = reason or "Auto sync is paused"
        self._set_state(auto_sync_enabled=enabled, sync_status_text=status_text)

    def submit_action(self, name: str, timeout: float = 180.0, cancel_sync: bool = False, **params) -> dict:
        if cancel_sync:
            self._cancel_sync_requested = True
            self._set_state(sync_status_text="Cancelling sync before emergency reset")
        request = ActionRequest(name=name, params=params)
        self._action_queue.put(request)
        if not request.event.wait(timeout):
            return {"ok": False, "error": f"Action '{name}' timed out"}
        return request.result or {"ok": False, "error": f"Action '{name}' failed without result"}

    def request_auto_sync(self, enabled: bool) -> dict:
        if enabled:
            self._set_auto_sync_enabled(True, "Auto sync is enabled")
            self._clear_blockers()
            self._set_phase("idle")
            if self.autopilot.connected and (not self.autopilot.is_on_ground or self.autopilot.armed):
                self._deferred_sync = True
                self._ready_from_checks = False
                self._notify_sync_error(
                    "Param update deferred: vehicle airborne",
                    "Auto sync is enabled, but the vehicle is not yet safe for ground-only writes.",
                    dedupe_key="sync-deferred-airborne",
                )
                self._set_state(
                    deferred=True,
                    flight_ready=False,
                    last_preflight_messages=[],
                    sync_status_text="Auto sync resumed. Parameter changes will wait until the vehicle is disarmed and settled on the ground.",
                )
            else:
                self._set_state(
                    deferred=False,
                    sync_status_text="Auto sync is enabled",
                )
            return {"ok": True, "auto_sync_enabled": True}

        pause_reason = "Stopping sync after the current packet..." if self.snapshot()["sync_in_progress"] else "Auto sync is paused by the user"
        self._set_auto_sync_enabled(False, pause_reason)
        self._deferred_sync = False
        self._ready_from_checks = False
        self._set_phase("idle")
        self._set_state(
            deferred=False,
            flight_ready=False,
            last_preflight_messages=[],
        )
        return {"ok": True, "auto_sync_enabled": False}

    def stop(self):
        self._running = False
        self._cancel_sync_requested = True
        self.qgc_notifier.close()

    def run(self):
        self._connect_and_prime(fetch_params=True)

        log.info("Performing initial reference fetch...")
        if self._refresh_reference():
            self._handle_reference_change(reason="initial")

        last_poll = time.time()
        log.info("Entering main loop (poll every %.1fs)...", POLL_INTERVAL)

        while self._running:
            self.autopilot.process_messages()
            self._refresh_dynamic_state()

            if not self.autopilot.heartbeat_ok:
                log.warning("Heartbeat timeout! Attempting reconnect...")
                self._set_state(reconnect_pending=True, flight_ready=False)
                try:
                    self._connect_and_prime(fetch_params=False)
                    self._params_refresh_pending = True
                    self._set_state(
                        reconnect_pending=False,
                        sync_status_text="Telemetry reconnected. Refreshing PX4 parameters in the background.",
                    )
                    self._deferred_sync = True
                except Exception as exc:
                    log.error("Reconnection failed: %s", exc)
                    time.sleep(2.0)
                    continue

            if self._params_refresh_pending and self.autopilot.connected and not self.snapshot()["sync_in_progress"] and not self._active_action:
                try:
                    self._refresh_params_cache()
                except Exception as exc:
                    log.warning("Deferred parameter refresh failed: %s", exc)

            currently_on_ground = self.autopilot.is_on_ground
            if currently_on_ground and not self._was_airborne:
                if self._on_ground_since == 0.0:
                    self._on_ground_since = time.time()
            elif currently_on_ground and self._was_airborne:
                self._on_ground_since = time.time()
            else:
                self._on_ground_since = 0.0

            if self._deferred_sync and self._auto_sync_enabled:
                if currently_on_ground and self.autopilot.armed:
                    self._set_state(
                        deferred=True,
                        sync_status_text="Deferred sync is waiting for the vehicle to disarm after landing.",
                    )
                elif (
                    currently_on_ground
                    and not self.autopilot.armed
                    and self._on_ground_since
                    and (time.time() - self._on_ground_since) >= GROUND_SETTLE_TIME
                ):
                    log.info("Ground-safe conditions restored. Applying deferred parameter sync...")
                    self._refresh_reference()
                    sync_result = self._do_sync(reason="deferred")
                    if sync_result.get("ok") and not sync_result.get("deferred"):
                        self._deferred_sync = False
                        self._set_state(deferred=False)
            self._was_airborne = not currently_on_ground

            self._process_one_action()

            now = time.time()
            if now - last_poll >= POLL_INTERVAL:
                last_poll = now
                if self._auto_sync_enabled:
                    changed = self._refresh_reference()
                    if changed:
                        self._handle_reference_change(reason="poll")

            time.sleep(0.05)

    def _handle_reference_change(self, reason: str = "poll"):
        if not self._auto_sync_enabled:
            return

        write_blocker = self.autopilot.parameter_write_blocker()
        if not write_blocker:
            log.info("Reference changed while safe on the ground; auto-applying sync")
            self._ready_from_checks = False
            self._deferred_sync = False
            self._set_state(
                deferred=False,
                flight_ready=False,
                sync_status_text="Reference changed. Auto sync is applying the ground-safe server subset.",
            )
            self._do_sync(reason=reason)
            return

        self._deferred_sync = True
        lower = write_blocker.lower()
        if "armed" in lower or "airborne" in lower:
            log.info("Reference changed while airborne/armed; deferring sync")
            self._notify_sync_error(
                "Param update deferred: vehicle airborne",
                write_blocker,
                dedupe_key="sync-deferred-airborne",
            )
            status_text = "Reference changed in flight. Auto sync will retry after landing."
        else:
            log.info("Reference changed, but ground sync is not safe yet: %s", write_blocker)
            self._notify_sync_visible(
                "Sync blocked: unsafe state",
                write_blocker,
                dedupe_key="sync-blocked-ground-state",
            )
            status_text = "Reference changed. Auto sync is waiting for a safe ground state."

        self._set_state(
            deferred=True,
            flight_ready=False,
            flight_blockers=[write_blocker],
            sync_status_text=status_text,
        )

    def _connect_and_prime(self, fetch_params: bool = True):
        self.autopilot.connect()
        if fetch_params or not self.autopilot.params:
            self.autopilot.fetch_all_params(progress_callback=self._refresh_dynamic_state)
            self._params_refresh_pending = False
        self._on_ground_since = time.time() if self.autopilot.is_on_ground else 0.0

        if HAS_PARAM_MAP and self.autopilot.params:
            self._ap_version = detect_version(self.autopilot.params)
        self._ref_version = ""
        if self.reboot:
            self.reboot.reset()
        self._ready_from_checks = False
        self._set_state(
            px4_connected=True,
            px4_system_id=self.autopilot.target_system,
            autopilot_param_count=len(self.autopilot.params),
            ap_version=self._ap_version,
            reboot_required=False,
            reboot_params=[],
            reconnect_pending=False,
            flight_blockers=[],
            last_preflight_messages=[],
            sync_status_text="PX4 connected" if self._auto_sync_enabled else self.snapshot()["sync_status_text"],
        )
        if self._ap_version:
            log.info("Autopilot version detected: v%s", self._ap_version)
        self._refresh_dynamic_state()

    def _refresh_params_cache(self):
        self.autopilot.fetch_all_params(progress_callback=self._refresh_dynamic_state)
        if HAS_PARAM_MAP and self.autopilot.params:
            self._ap_version = detect_version(self.autopilot.params)
        self._params_refresh_pending = False
        self._set_state(
            px4_connected=True,
            autopilot_param_count=len(self.autopilot.params),
            ap_version=self._ap_version,
            sync_status_text="PX4 parameters refreshed after reconnect" if self._auto_sync_enabled else "Auto sync is paused by the user",
        )
        self._refresh_dynamic_state()

    def _refresh_reference(self) -> bool:
        changed = self.reference.fetch()
        self._set_state(
            reference_reachable=self.reference.last_fetch_ok,
            reference_param_count=len(self.reference.params),
        )
        if changed:
            self._last_reference_change = time.time()
        return changed

    def _refresh_dynamic_state(self):
        landed_state = self.autopilot.landed_state
        landed_text = {
            1: "ON_GROUND",
            2: "IN_AIR",
            3: "TAKEOFF",
            4: "LANDING",
        }.get(landed_state, f"UNKNOWN({landed_state})")
        last_ack = self.autopilot.last_command_ack
        last_statustext = self.autopilot.last_statustext
        snapshot = self.snapshot()
        blockers = snapshot["flight_blockers"]
        reboot_blocks_flight = snapshot["auto_sync_enabled"] and snapshot["reboot_required"]
        flight_ready = (
            self._ready_from_checks
            and self.autopilot.connected
            and self.autopilot.is_on_ground
            and not snapshot["sync_in_progress"]
            and not snapshot["reconnect_pending"]
            and not reboot_blocks_flight
            and not blockers
        )
        self._set_state(
            px4_connected=self.autopilot.connected,
            px4_system_id=self.autopilot.target_system,
            landed_state=landed_state,
            landed_state_text=landed_text,
            armed=self.autopilot.armed,
            mode_text=self.autopilot.mode_text,
            autopilot_param_count=len(self.autopilot.params),
            blacklisted_count=len(self.synchronizer._blacklisted),
            last_command_ack=last_ack,
            last_command_result=last_ack["result_text"] if last_ack else "",
            last_statustext=last_statustext["text"] if last_statustext else "",
            takeoff_altitude=self._resolve_takeoff_altitude(),
            relative_altitude_m=self.autopilot.relative_altitude_m(),
            takeoff_behavior="No mission is auto-loaded. Takeoff uses PX4 multicopter takeoff behavior toward the active PX4 MIS_TAKEOFF_ALT. The dashboard does not override the stock SITL airframe defaults.",
            flight_ready=flight_ready,
            auto_sync_enabled=self._auto_sync_enabled,
        )
        if not self._active_action:
            if snapshot["sync_in_progress"]:
                phase = "syncing"
            elif snapshot["reconnect_pending"]:
                phase = "rebooting"
            elif self.autopilot.mode_text in VTOL_LAND_MODE_SET or landed_state == MAV_LANDED_STATE_LANDING:
                phase = "landing"
            elif self.autopilot.mode_text == "AUTO TAKEOFF" or landed_state == MAV_LANDED_STATE_TAKEOFF:
                phase = "taking_off"
            else:
                phase = "ready" if flight_ready else "idle"
            if phase != snapshot["flight_action_phase"]:
                self._set_state(flight_action_phase=phase)
        self._refresh_gz_gui_state()
        if not self.autopilot.connected:
            self._ready_from_checks = False

    def _refresh_gz_gui_state(self):
        if not self._sitl_manager:
            self._set_state(gz_gui_running=False)
            return
        try:
            result = self._run_sitl_manager("gui-status")
            self._set_state(gz_gui_running=result.returncode == 0)
        except Exception:
            self._set_state(gz_gui_running=False)

    def _resolve_takeoff_altitude(self) -> float:
        params_sources = [self.autopilot.params, self.reference.params]
        for params in params_sources:
            if "MIS_TAKEOFF_ALT" in params:
                return float(params["MIS_TAKEOFF_ALT"][0])
        return DEFAULT_TAKEOFF_ALT

    def _is_vtol_profile(self) -> bool:
        return "vtol" in self._sim_profile.lower()

    def _takeoff_command(self) -> int:
        return mavutil.mavlink.MAV_CMD_NAV_TAKEOFF

    def _land_command(self) -> int:
        return mavutil.mavlink.MAV_CMD_NAV_LAND

    def _run_sitl_manager(self, *args: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            [self._sitl_manager, *args],
            capture_output=True,
            text=True,
            timeout=60,
            check=False,
        )

    def _restart_local_sitl(self, clean_state: bool = False, stock_reset: bool = False) -> dict:
        if not self._sitl_manager:
            return {"ok": False, "error": "Local SITL manager is not configured"}

        if clean_state:
            log.info("Resetting local SITL state via %s", self._sitl_manager)
            restart = self._run_sitl_manager("full-reset", self._sim_profile)
            if restart.returncode != 0:
                error_text = restart.stderr.strip() or restart.stdout.strip() or "Local SITL full reset failed"
                blockers = [error_text]
                self._set_state(flight_blockers=blockers, reconnect_pending=False, flight_ready=False)
                self._notify_qgc(f"Reset failed: {error_text}", mavutil.mavlink.MAV_SEVERITY_ERROR)
                return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        else:
            log.info("MAVLink reboot denied, restarting local SITL via %s", self._sitl_manager)
            restart = self._run_sitl_manager("restart", self._sim_profile)
            if restart.returncode != 0:
                error_text = restart.stderr.strip() or restart.stdout.strip() or "Local SITL restart failed"
                blockers = [error_text]
                self._set_state(flight_blockers=blockers, reconnect_pending=False, flight_ready=False)
                self._notify_qgc(f"Restart failed: {error_text}", mavutil.mavlink.MAV_SEVERITY_ERROR)
                return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        self._set_state(reconnect_pending=True, flight_ready=False)
        deadline = time.time() + 45.0
        last_error = "PX4 did not reconnect after local restart"
        while time.time() < deadline:
            try:
                time.sleep(1.5)
                self._connect_and_prime(fetch_params=False)
                self._params_refresh_pending = True
                self.autopilot._last_command_ack = {
                    "command": int(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN),
                    "result": int(mavutil.mavlink.MAV_RESULT_ACCEPTED),
                    "result_text": "reset_locally" if clean_state else "restarted_locally",
                    "result_param1": 0,
                    "result_param2": 0,
                    "progress": 100,
                    "timestamp": time.time(),
                }
                self._set_state(
                    reconnect_pending=False,
                    deferred=False,
                    sync_status_text="PX4 restarted locally and reconnected. Refreshing PX4 parameters in the background.",
                )
                self._refresh_gz_gui_state()
                if stock_reset:
                    self._emit_event(
                        "success",
                        "Stock reset complete",
                        "Stock reset complete",
                        f"Restored stock PX4 defaults from {self._stock_defaults_source} and reconnected PX4.",
                        dedupe_key="stock-reset-complete",
                    )
                else:
                    self._notify_qgc("PX4 restarted locally and reconnected", mavutil.mavlink.MAV_SEVERITY_NOTICE)
                return {"ok": True}
            except Exception as exc:
                last_error = str(exc)
                time.sleep(1.0)

        blockers = [last_error]
        self._set_state(flight_blockers=blockers, reconnect_pending=False, flight_ready=False)
        if stock_reset:
            self._emit_event(
                "error",
                "Stock reset failed",
                "Sync failed: stock reset",
                last_error,
                dedupe_key="stock-reset-failed",
            )
        else:
            self._notify_qgc(f"Restart failed: {last_error}", mavutil.mavlink.MAV_SEVERITY_ERROR)
        return {"ok": False, "error": last_error, "flight_blockers": blockers}

    def _set_phase(self, phase: str):
        self._set_state(flight_action_phase=phase)

    def _clear_blockers(self):
        self._set_state(flight_blockers=[], last_preflight_messages=[])

    def _ensure_takeoff_configuration(self) -> dict:
        self._set_state(takeoff_altitude=self._resolve_takeoff_altitude())
        return {"ok": True, "changed": []}

    def _process_one_action(self):
        try:
            request = self._action_queue.get_nowait()
        except queue.Empty:
            return

        self._active_action = request.name
        try:
            request.result = self._execute_action(request)
        except Exception as exc:
            log.error("Action '%s' failed: %s", request.name, exc, exc_info=True)
            blockers = [str(exc)]
            self._ready_from_checks = False
            self._set_state(flight_blockers=blockers, flight_ready=False, flight_action_phase="error")
            request.result = {"ok": False, "error": str(exc), "flight_blockers": blockers}
        finally:
            if self._active_action != "takeoff" or not request.result.get("ok"):
                self._set_phase("ready" if self.snapshot()["flight_ready"] else "idle")
            self._active_action = ""
            request.event.set()

    def _execute_action(self, request: ActionRequest) -> dict:
        if request.name == "sync_now":
            return self._action_sync_now()
        if request.name == "set_auto_sync":
            return self._action_set_auto_sync(bool(request.params.get("enabled")))
        if request.name == "takeoff":
            return self._action_takeoff()
        if request.name == "land":
            return self._action_land()
        if request.name == "reboot":
            return self._action_reboot(auto=False)
        if request.name == "reset_stock":
            return self._action_reset_stock()
        if request.name == "restart_clean":
            return self._action_restart_clean()
        if request.name == "force_restart_clean":
            return self._action_force_restart_clean()
        if request.name == "open_gz_gui":
            return self._action_open_gz_gui()
        return {"ok": False, "error": f"Unknown action: {request.name}"}

    def _prepare_reference_params(self) -> tuple[dict[str, tuple], list[dict], dict, str, list[dict]]:
        ref_params = self.reference.params
        mapping_log: list[dict] = []
        stats = {"mapped": 0, "removed": 0, "split": 0}
        version_chain = ""
        filtered_violations: list[dict] = []

        if HAS_PARAM_MAP and self._ap_version and ref_params:
            self._ref_version = detect_version(ref_params)
            if self._ref_version != self._ap_version:
                mapper = VersionMapper(self._ref_version, self._ap_version, self.autopilot.params)
                ref_params = mapper.translate(ref_params)
                mapping_log.extend(mapper.get_mapping_report())
                stats["mapped"] += mapper.stats["mapped"] + mapper.stats.get("reverse_mapped", 0)
                stats["removed"] += mapper.stats["removed"]
                stats["split"] += mapper.stats["split"]
                version_chain = mapper.get_version_chain_display()
                log.info(
                    "Version mapping v%s -> v%s: %d mapped, %d removed, %d split, chain: %s",
                    self._ref_version,
                    self._ap_version,
                    mapper.stats["mapped"] + mapper.stats.get("reverse_mapped", 0),
                    mapper.stats["removed"],
                    mapper.stats["split"],
                    version_chain,
                )
            else:
                version_chain = f"v{self._ap_version} (same version)"
                self._ref_version = self._ap_version

            if self.profile_adapter:
                ref_params = self.profile_adapter.adapt(ref_params)
                mapping_log.extend(self.profile_adapter.get_mapping_report())
                stats["mapped"] += self.profile_adapter.stats["runtime_profile"]

        if self.safety and self._safety_filters_enabled and ref_params:
            ref_params, filtered_violations = self.safety.filter_params(ref_params, server_sync=True)

        annotated_violations = annotate_filtered_violations(filtered_violations)
        filtered_only = [item for item in annotated_violations if item.get("action") == "filtered"]
        source_filtered_params = [
            f"{item['name']} — {item['reason']}"
            for item in filtered_only[:100]
        ]
        source_filtered_groups = summarize_filtered_groups(filtered_only)
        version_summary = {
            "reference_version": self._ref_version or "unknown",
            "autopilot_version": self._ap_version or "unknown",
            "chain": version_chain or f"v{self._ap_version or self._ref_version or 'unknown'}",
            "mapped_count": stats["mapped"],
            "removed_count": stats["removed"],
            "split_count": stats["split"],
            "representative_mappings": mapping_log[:8],
        }

        self._set_state(
            ref_version=self._ref_version,
            ap_version=self._ap_version,
            mapped_count=stats["mapped"],
            removed_count=stats["removed"],
            split_count=stats["split"],
            mapping_log=mapping_log[:100],
            version_chain=version_chain or f"v{self._ap_version or self._ref_version or 'unknown'}",
            source_filtered_count=len(filtered_only),
            source_filtered_params=source_filtered_params,
            source_filtered_summary=format_scoped_summary(filtered_only) if self._safety_filters_enabled else "Safety filters are disabled",
            source_filtered_groups=source_filtered_groups,
            safety_violations=annotated_violations[:100] if self._safety_filters_enabled else [],
            filtered_count=0,
            filtered_params=[],
            filtered_summary="No changed parameters were blocked",
            filtered_groups=[],
            safety_filters_enabled=self._safety_filters_enabled,
            server_sync_policy=self._sync_policy_text(),
            version_summary=version_summary,
        )
        return ref_params, mapping_log, stats, version_chain, annotated_violations

    def _do_sync(self, reason: str = "manual") -> dict:
        if not self.reference.params:
            error = "Reference parameters are not loaded"
            self._emit_sync_event("error", "Sync failed", "Sync failed: no reference", error, dedupe_key="sync-failed-no-reference")
            return {"ok": False, "error": error}
        if not self.autopilot.connected:
            error = "PX4 is not connected"
            self._emit_sync_event("error", "Sync failed", "Sync failed: PX4 offline", error, dedupe_key="sync-failed-px4-offline")
            return {"ok": False, "error": error}
        write_blocker = self.autopilot.parameter_write_blocker()
        if write_blocker:
            log.warning("Blocking parameter sync (%s): %s", reason, write_blocker)
            airborne_guard = "airborne" in write_blocker.lower() or self.autopilot.landed_state in (2, 3, 4)
            if airborne_guard:
                self._deferred_sync = True
                self._emit_sync_event(
                    "error",
                    "Sync deferred",
                    "Param update deferred: vehicle airborne",
                    write_blocker,
                    dedupe_key="sync-deferred-airborne",
                )
                self._set_state(
                    deferred=True,
                    flight_blockers=[write_blocker],
                    flight_ready=False,
                    sync_status_text="Reference changes are deferred until the vehicle lands and settles.",
                )
                return {
                    "ok": True,
                    "changed": False,
                    "deferred": True,
                    "error": write_blocker,
                    "flight_blockers": [write_blocker],
                }

            blocker_text = write_blocker.lower()
            if "armed" in blocker_text or "airborne" in blocker_text:
                self._emit_sync_event(
                    "error",
                    "Sync blocked",
                    "Param update blocked: unsafe state",
                    write_blocker,
                    dedupe_key="sync-blocked-unsafe",
                )
            else:
                self._emit_sync_event(
                    "error",
                    "Sync blocked",
                    "Sync blocked: unsafe state",
                    write_blocker,
                    dedupe_key=f"sync-blocked:{write_blocker}",
                )
            self._set_state(
                flight_blockers=[write_blocker],
                flight_ready=False,
                sync_status_text=write_blocker,
            )
            return {"ok": False, "error": write_blocker, "flight_blockers": [write_blocker]}

        self._set_state(sync_in_progress=True)
        if not self._active_action:
            self._set_phase("syncing")

        cycle_key = self._next_sync_cycle()
        try:
            self._emit_sync_event(
                "info",
                "Sync started",
                "Sync started",
                f"Reason: {reason}. Ground-only server subset sync has started.",
                dedupe_key=f"{cycle_key}:start",
            )
            ref_params, _, mapping_stats, version_chain, filtered_violations = self._prepare_reference_params()
            mapping_message = format_mapping_message(mapping_stats, version_chain)
            if mapping_message:
                self._emit_sync_event(
                    "info",
                    "Version mapping",
                    mapping_message,
                    format_mapping_detail(mapping_stats, version_chain),
                    dedupe_key=f"{cycle_key}:mapping",
                )

            scoped_message = format_scoped_message(filtered_violations)
            if scoped_message:
                self._emit_sync_event(
                    "info",
                    "Reference scope",
                    scoped_message,
                    format_scoped_detail(filtered_violations),
                    dedupe_key=f"{cycle_key}:scope",
                )

            diff = self.synchronizer.compute_diff(ref_params, self.autopilot.params)

            safety_violations = []
            if self.safety and self._safety_filters_enabled:
                diff, safety_violations = self.safety.filter_diff(diff, server_sync=True)
            annotated_diff_violations = annotate_filtered_violations(safety_violations)
            blocked_changed = [item for item in annotated_diff_violations if item.get("action") == "filtered"]
            all_violations = filtered_violations + annotated_diff_violations
            self._set_state(
                safety_violations=all_violations[:100],
                filtered_count=len(blocked_changed),
                filtered_params=[f"{item['name']} — {item['reason']}" for item in blocked_changed[:100]],
                filtered_summary=format_filtered_summary(blocked_changed),
                filtered_groups=summarize_filtered_groups(blocked_changed),
                last_diff_count=len(diff),
                missing_params=len(self.synchronizer._missing_logged),
            )

            diff_filtered_message = format_filtered_message(annotated_diff_violations)
            if diff_filtered_message:
                self._emit_sync_event(
                    "warning",
                    "Changed params blocked",
                    diff_filtered_message,
                    format_filtered_detail(annotated_diff_violations),
                    dedupe_key=f"{cycle_key}:blocked",
                )

            if not diff:
                log.info("All parameters are already in sync")
                self._emit_sync_event(
                    "success",
                    "Sync complete",
                    "Sync complete",
                    "Ground-safe server subset already matches active PX4 parameters.",
                    dedupe_key=f"{cycle_key}:complete",
                )
                self._set_state(
                    recent_changes=[],
                    sync_status_text="Ground-safe server subset is already in sync",
                )
                return {"ok": True, "changed": False}

            log.info("Syncing %d parameter(s) via batch send (%s)...", len(diff), reason)
            result = self.synchronizer.sync_batch(diff, should_cancel=self._sync_cancelled)
            if result.cancelled:
                log.info("Sync cancelled by user")
                self._emit_sync_event(
                    "error",
                    "Sync cancelled",
                    "Sync failed: cancelled",
                    "The sync operation was cancelled before all parameter writes completed.",
                    dedupe_key=f"{cycle_key}:cancelled",
                )
                self._set_state(
                    last_sync_time=result.elapsed,
                    sync_status_text="Sync paused by the user",
                    flight_blockers=[],
                )
                return {"ok": False, "cancelled": True, "error": "Sync cancelled"}
            log.info(
                "Sync complete in %.1fs: %d acked, %d verified, %d retry OK, %d failed (batch delay: %.1fms)",
                result.elapsed,
                result.acked,
                result.verified,
                result.retry_success,
                result.failed,
                result.batch_delay_ms,
            )
            recent_changes = []
            for detail in result.details[:50]:
                status = detail["status"]
                recent_changes.append({
                    "name": detail["name"],
                    "ref": detail["ref_val"],
                    "current": detail["ap_val"],
                    "type": "INT32" if detail["name"] in self.autopilot.params and self.autopilot.params[detail["name"]][1] == MAV_PARAM_TYPE_INT32 else "FLOAT",
                    "status": status,
                })

            reboot_params = self.snapshot()["reboot_params"]
            reboot_required = self.snapshot()["reboot_required"]
            if self.reboot:
                for name, _, _ in diff:
                    self.reboot.check(name)
                reboot_required = self.reboot.reboot_needed
                reboot_params = list(self.reboot.triggered_params)
                if reboot_required:
                    log.warning(self.reboot.get_summary())
                    self._emit_sync_event(
                        "warning",
                        "Reboot required",
                        f"Reboot required: {len(reboot_params)}",
                        self.reboot.get_summary(),
                        dedupe_key=f"{cycle_key}:reboot",
                    )

            self._ready_from_checks = False
            sync_status_text = (
                f"Last sync finished in {result.elapsed:.1f}s with {result.failed} failed parameter(s)"
                if result.failed
                else f"Last sync finished in {result.elapsed:.1f}s"
            )
            self._set_state(
                last_sync_time=result.elapsed,
                last_sync_acked=result.acked,
                last_sync_noack=result.total - result.acked,
                verified_count=result.verified,
                retry_success_count=result.retry_success,
                failed_count=result.failed,
                total_syncs=self.snapshot()["total_syncs"] + 1,
                recent_changes=recent_changes,
                deferred=False,
                blacklisted_count=len(self.synchronizer._blacklisted),
                autopilot_param_count=len(self.autopilot.params),
                reboot_required=reboot_required,
                reboot_params=reboot_params,
                flight_ready=False,
                sync_status_text=sync_status_text,
            )
            if reboot_required and self._auto_sync_enabled and reason in {"initial", "poll", "deferred"}:
                self._set_auto_sync_enabled(
                    False,
                    "Auto sync paused: reboot-required parameters were applied",
                )
            if result.failed:
                self._emit_sync_event(
                    "warning",
                    "Parameters updated",
                    format_param_update_message(result.details, result.failed),
                    format_param_update_detail(result.details, result.failed),
                    dedupe_key=f"{cycle_key}:updated",
                )
                self._emit_sync_event(
                    "error",
                    "Sync failed",
                    f"Sync failed: {result.failed}",
                    f"{result.failed} parameter(s) failed verification or retry.",
                    dedupe_key=f"{cycle_key}:failed",
                )
            else:
                self._emit_sync_event(
                    "success",
                    "Parameters updated",
                    format_param_update_message(result.details, result.failed),
                    format_param_update_detail(result.details, result.failed),
                    dedupe_key=f"{cycle_key}:updated",
                )
                self._emit_sync_event(
                    "success",
                    "Sync complete",
                    "Sync complete",
                    f"Applied {result.acked + result.verified + result.retry_success} parameter updates in {result.elapsed:.1f}s.",
                    dedupe_key=f"{cycle_key}:complete",
                )
            return {
                "ok": True,
                "changed": True,
                "reboot_required": reboot_required,
                "reboot_params": reboot_params,
            }
        finally:
            self._set_state(sync_in_progress=False)
            if not self._active_action:
                self._set_phase("idle")
            self._refresh_dynamic_state()

    def _collect_recent_messages(self, since_timestamp: float) -> tuple[list[str], list[str]]:
        entries = self.autopilot.get_statustexts_since(since_timestamp)
        texts = [entry["text"] for entry in entries]
        blockers = [text for text in texts if is_blocking_statustext(text)]
        return texts[-10:], blockers

    def _drain_and_collect_messages(
        self,
        since_timestamp: float,
        drain_time: float = 0.0,
    ) -> tuple[list[str], list[str]]:
        if drain_time > 0.0:
            self.autopilot.drain_messages(drain_time)
        return self._collect_recent_messages(since_timestamp)

    def _action_set_auto_sync(self, enabled: bool) -> dict:
        return self.request_auto_sync(enabled)

    def _action_sync_now(self) -> dict:
        self._set_phase("syncing")
        self._clear_blockers()
        self._refresh_reference()
        if not self.reference.params:
            blockers = ["Reference server is unreachable"]
            self._set_state(flight_blockers=blockers, flight_ready=False, reference_reachable=False)
            self._emit_sync_event(
                "error",
                "Sync failed",
                "Sync failed: reference offline",
                blockers[0],
                dedupe_key="sync-failed-reference-offline",
            )
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        restore_cancel = self._cancel_sync_requested
        self._cancel_sync_requested = False
        try:
            return self._do_sync(reason="manual")
        finally:
            self._cancel_sync_requested = restore_cancel

    def _action_reboot(self, auto: bool) -> dict:
        label = "automatic reboot" if auto else "manual reboot"
        if self.autopilot.armed:
            blockers = ["Vehicle must be disarmed before reboot"]
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Reboot blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        if not self.autopilot.is_on_ground:
            blockers = ["Vehicle must be on the ground before reboot"]
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Reboot blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        self._set_phase("rebooting")
        self._set_state(reconnect_pending=True, flight_ready=False)
        sent_at = self.autopilot.send_command_long(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
        ack = self.autopilot.wait_for_command_ack(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            sent_at,
            timeout=5.0,
        )
        if not ack or not is_ack_success(ack["result"]):
            if self._sitl_manager and ack and ack["result"] == mavutil.mavlink.MAV_RESULT_DENIED:
                return self._restart_local_sitl()
            blockers = [f"Reboot command {label} was {command_result_text(ack['result'])}" if ack else "No COMMAND_ACK received for reboot"]
            self._set_state(flight_blockers=blockers, reconnect_pending=False, flight_ready=False)
            self._notify_qgc(f"Reboot failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_ERROR)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        log.info("Reboot command accepted, waiting for PX4 to come back...")
        self._notify_qgc("PX4 reboot accepted. Waiting for reconnect", mavutil.mavlink.MAV_SEVERITY_NOTICE)
        deadline = time.time() + 45.0
        last_error = "PX4 did not reconnect after reboot"
        while time.time() < deadline:
            try:
                time.sleep(1.5)
                self._connect_and_prime(fetch_params=False)
                self._params_refresh_pending = True
                self._set_state(
                    reconnect_pending=False,
                    deferred=False,
                    sync_status_text="PX4 reboot complete and reconnected. Refreshing PX4 parameters in the background.",
                )
                self._notify_qgc("PX4 reboot complete and reconnected", mavutil.mavlink.MAV_SEVERITY_NOTICE)
                return {"ok": True}
            except Exception as exc:
                last_error = str(exc)
                time.sleep(1.0)

        blockers = [last_error]
        self._set_state(flight_blockers=blockers, reconnect_pending=False, flight_ready=False)
        self._notify_qgc(f"Reboot failed: {last_error}", mavutil.mavlink.MAV_SEVERITY_ERROR)
        return {"ok": False, "error": last_error, "flight_blockers": blockers}

    def _action_restart_clean(self) -> dict:
        return self._action_reset_stock()

    def _action_reset_stock(self) -> dict:
        if self.autopilot.armed:
            blockers = ["Vehicle must be disarmed before resetting PX4 to stock defaults"]
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Reset blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        if not self.autopilot.is_on_ground:
            blockers = ["Vehicle must be on the ground before resetting PX4 to stock defaults"]
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Reset blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        self._set_phase("rebooting")
        self._set_state(
            reconnect_pending=True,
            flight_ready=False,
            flight_blockers=[],
            sync_status_text="Resetting PX4 to stock SITL defaults and restarting",
        )
        self._emit_event(
            "warning",
            "Stock reset started",
            "Stock reset started",
            f"Restoring stock PX4 defaults from {self._stock_defaults_source}, clearing SITL state, and respawning the vehicle.",
            dedupe_key="stock-reset-started",
        )
        return self._restart_local_sitl(clean_state=True, stock_reset=True)

    def _action_force_restart_clean(self) -> dict:
        self._ready_from_checks = False
        self._deferred_sync = False
        self._set_phase("rebooting")
        self._set_state(
            reconnect_pending=True,
            deferred=False,
            flight_ready=False,
            flight_blockers=[],
            sync_status_text="Force resetting PX4 SITL state and restarting",
        )
        self._notify_qgc("Force reset requested for PX4 SITL", mavutil.mavlink.MAV_SEVERITY_WARNING)
        return self._restart_local_sitl(clean_state=True)

    def _action_open_gz_gui(self) -> dict:
        if not self._sitl_manager:
            blockers = ["Local SITL manager is not configured"]
            self._set_state(flight_blockers=blockers)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        result = self._run_sitl_manager("open-gui")
        if result.returncode != 0:
            error_text = result.stderr.strip() or result.stdout.strip() or "Failed to open Gazebo GUI"
            blockers = [error_text]
            self._set_state(flight_blockers=blockers)
            self._notify_qgc(f"3D view failed: {error_text}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        time.sleep(1.0)
        self._refresh_gz_gui_state()
        if not self.snapshot()["gz_gui_running"]:
            blockers = ["Gazebo GUI process exited immediately. Check graphics/OpenGL support."]
            self._set_state(flight_blockers=blockers, gz_gui_running=False)
            self._notify_qgc(f"3D view failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        self._notify_qgc("Gazebo 3D view opened", mavutil.mavlink.MAV_SEVERITY_NOTICE)
        return {"ok": True}

    def _run_prearm_checks(self) -> dict:
        self._set_phase("checking")
        self._clear_blockers()
        sent_at = self.autopilot.send_command_long(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)
        ack = self.autopilot.wait_for_command_ack(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS, sent_at, timeout=4.0)
        messages, blockers = self._drain_and_collect_messages(sent_at, drain_time=1.5)

        if not ack:
            blockers = blockers or ["No COMMAND_ACK received for prearm checks"]
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Prearm failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        if not is_ack_success(ack["result"]):
            blockers = blockers or [f"Prearm checks were {ack['result_text']}"]
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Prearm failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        stability_since = time.time()
        stability_messages, stability_blockers = self._drain_and_collect_messages(
            stability_since,
            drain_time=PREARM_STABILITY_WINDOW,
        )
        messages = (messages + stability_messages)[-10:]
        if stability_blockers:
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=stability_blockers, flight_ready=False)
            self._notify_qgc(f"Prearm unstable: {stability_blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": stability_blockers[0], "flight_blockers": stability_blockers}
        if not self.autopilot.connected or not self.autopilot.is_on_ground:
            blockers = ["Vehicle readiness changed before arming"]
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Prearm unstable: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        self._ready_from_checks = not blockers and not self.snapshot()["reboot_required"]
        self._set_state(
            last_preflight_messages=messages,
            flight_blockers=blockers,
            flight_ready=self._ready_from_checks,
        )
        if blockers:
            self._notify_qgc(f"Prearm blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        self._notify_qgc("Prearm checks passed", mavutil.mavlink.MAV_SEVERITY_NOTICE)
        return {"ok": True}

    def _is_retryable_health_issue(self, result: dict | None) -> bool:
        if not result or result.get("ok"):
            return False
        texts = list(result.get("flight_blockers") or [])
        error_text = result.get("error")
        if error_text:
            texts.append(str(error_text))
        combined = " | ".join(texts).upper()
        patterns = (
            "TEMPORARILY_REJECTED",
            "PREFLIGHT FAIL",
            "HEALTH",
            "UNSTABLE",
            "MISSING DATA",
            "NO CONNECTION TO THE GCS",
            "AIRSPEED SELECTOR MODULE DOWN",
            "SYSTEM POWER UNAVAILABLE",
            "HEADING ESTIMATE INVALID",
        )
        return any(pattern in combined for pattern in patterns)

    def _wait_for_health_settle(self, timeout: float = ARM_HEALTH_SETTLE_TIMEOUT) -> dict:
        deadline = time.time() + timeout
        clear_since = None
        last_messages: list[str] = []
        last_blockers: list[str] = []

        while time.time() < deadline:
            since = time.time()
            messages, blockers = self._drain_and_collect_messages(since, drain_time=ARM_HEALTH_POLL_WINDOW)
            last_messages = messages or last_messages
            if blockers:
                last_blockers = blockers
                clear_since = None
                self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
                continue

            if not self.autopilot.connected or self.autopilot.armed or not self.autopilot.is_on_ground:
                clear_since = None
                last_blockers = ["Vehicle readiness changed while waiting for PX4 health to settle"]
                self._set_state(last_preflight_messages=messages, flight_blockers=last_blockers, flight_ready=False)
                continue

            if clear_since is None:
                clear_since = time.time()
                self._set_state(last_preflight_messages=messages, flight_blockers=[], flight_ready=False)
            elif time.time() - clear_since >= ARM_HEALTH_CLEAR_WINDOW:
                self._set_state(last_preflight_messages=messages, flight_blockers=[], flight_ready=False)
                return {"ok": True}

        blockers = last_blockers or ["PX4 health checks did not settle in time for arming"]
        self._set_state(last_preflight_messages=last_messages, flight_blockers=blockers, flight_ready=False)
        return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

    def _prepare_and_arm_vehicle(self) -> dict:
        deadline = time.time() + ARM_HEALTH_SETTLE_TIMEOUT
        last_failure: dict | None = None
        attempt = 0

        while time.time() < deadline:
            attempt += 1
            prearm = self._run_prearm_checks()
            if not prearm.get("ok"):
                last_failure = prearm
                if not self._is_retryable_health_issue(prearm):
                    return prearm
            else:
                arm_result = self._arm_vehicle()
                if arm_result.get("ok"):
                    return arm_result
                last_failure = arm_result
                if not self._is_retryable_health_issue(arm_result):
                    return arm_result

            remaining = deadline - time.time()
            if remaining <= 0:
                break

            blockers = (last_failure or {}).get("flight_blockers") or [last_failure.get("error")] if last_failure else []
            blocker_text = blockers[0] if blockers else "PX4 health still settling"
            log.info("Retrying arm after transient health blocker: %s", blocker_text)
            self._notify_qgc(
                f"Waiting for PX4 health to settle before retrying arm: {blocker_text}",
                mavutil.mavlink.MAV_SEVERITY_NOTICE,
            )
            settle = self._wait_for_health_settle(timeout=min(remaining, ARM_HEALTH_SETTLE_TIMEOUT))
            if not settle.get("ok"):
                return last_failure or settle

        return last_failure or {"ok": False, "error": "PX4 health checks did not settle in time for arming", "flight_blockers": ["PX4 health checks did not settle in time for arming"]}

    def _arm_vehicle(self) -> dict:
        self._set_phase("arming")
        sent_at = self.autopilot.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            1,
            0,
        )
        ack = self.autopilot.wait_for_command_ack(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            sent_at,
            timeout=5.0,
        )
        messages, blockers = self._drain_and_collect_messages(sent_at, drain_time=ARM_STATUSTEXT_GRACE)

        if not ack:
            blockers = blockers or ["No COMMAND_ACK received for arm command"]
        elif not is_ack_success(ack["result"]):
            blockers = blockers or [f"Arm command was {ack['result_text']}"]

        if blockers:
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Arm failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        if not self.autopilot.wait_until_armed(True, timeout=5.0):
            blockers = ["Vehicle did not report armed state after arm command"]
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Arm failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        stability_since = time.time()
        stability_messages, stability_blockers = self._drain_and_collect_messages(
            stability_since,
            drain_time=POST_ARM_STABILITY_WINDOW,
        )
        messages = (messages + stability_messages)[-10:]
        if stability_blockers or not self.autopilot.armed:
            blockers = stability_blockers or ["Vehicle disarmed during post-arm safety checks"]
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Arm failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        self._set_state(armed=True, flight_blockers=[], flight_ready=True)
        self._notify_qgc("Vehicle armed", mavutil.mavlink.MAV_SEVERITY_NOTICE)
        return {"ok": True}

    def _send_takeoff(self) -> dict:
        self._set_phase("taking_off")
        command = self._takeoff_command()
        try:
            payload, target_altitude = self._build_takeoff_command_payload()
        except RuntimeError as exc:
            blockers = [str(exc)]
            self._ready_from_checks = False
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Takeoff failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        sent_at = self.autopilot.send_command_long(
            command,
            *payload,
        )
        ack = self.autopilot.wait_for_command_ack(command, sent_at, timeout=5.0)
        messages, blockers = self._collect_recent_messages(sent_at)
        expected_modes = {"AUTO TAKEOFF"}

        if ack and is_ack_success(ack["result"]):
            if self.autopilot.wait_for_mode_text(expected_modes, timeout=6.0):
                self._set_state(flight_blockers=[], flight_ready=False)
                message = (
                    f"Takeoff accepted to {target_altitude:.1f} m. PX4 multicopter takeoff path active"
                    if self._is_vtol_profile()
                    else f"Takeoff accepted to {target_altitude:.1f} m AGL"
                )
                self._notify_qgc(message, mavutil.mavlink.MAV_SEVERITY_NOTICE)
                return {"ok": True}
            blockers = blockers or ["Takeoff command was accepted, but PX4 did not enter takeoff mode"]
            self._ready_from_checks = False
            self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Takeoff failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        if not ack:
            if self.autopilot.wait_for_mode_text(expected_modes, timeout=4.0):
                self._set_state(flight_blockers=[], flight_ready=False)
                if self._is_vtol_profile():
                    self._notify_qgc(
                        f"Takeoff accepted to {target_altitude:.1f} m. PX4 multicopter takeoff path active",
                        mavutil.mavlink.MAV_SEVERITY_NOTICE,
                    )
                    return {"ok": True}
                return {"ok": True}
            blockers = blockers or ["No COMMAND_ACK received for takeoff command"]
        else:
            blockers = blockers or [f"Takeoff command was {ack['result_text']}"]

        self._ready_from_checks = False
        self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
        self._notify_qgc(f"Takeoff failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
        return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

    def _build_takeoff_command_payload(self) -> tuple[list[float], float]:
        relative_altitude = self._resolve_takeoff_altitude()
        # Let PX4 compute the AMSL target from the current altitude and MIS_TAKEOFF_ALT.
        # Sending explicit global altitude here caused unstable altitude references in GZ VTOL.
        return ([0.0, 0.0, 0.0, float("nan"), float("nan"), float("nan"), float("nan")], relative_altitude)

    def _build_land_command_payload(self) -> list[float]:
        return [0.0] * 7

    def _prepare_for_land(self) -> dict:
        if not self.autopilot.armed and self.autopilot.is_on_ground:
            blockers = ["Vehicle is already on the ground"]
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"Land blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        self._set_state(flight_blockers=[], flight_ready=False, last_preflight_messages=[])
        return {"ok": True}

    def _action_takeoff(self) -> dict:
        self._clear_blockers()
        self._notify_qgc("Takeoff requested from dashboard", mavutil.mavlink.MAV_SEVERITY_NOTICE)
        if self._auto_sync_enabled:
            self._set_phase("syncing")

            self._refresh_reference()
            if not self.reference.params:
                blockers = ["Reference server is unreachable"]
                self._set_state(flight_blockers=blockers, flight_ready=False)
                self._notify_qgc(f"Takeoff blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
                return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

            sync_result = self._do_sync(reason="takeoff")
            if not sync_result.get("ok"):
                return sync_result

            if self.snapshot()["reboot_required"]:
                reboot_result = self._action_reboot(auto=True)
                if not reboot_result.get("ok"):
                    return reboot_result
                post_reboot_sync = self._do_sync(reason="post-reboot")
                if not post_reboot_sync.get("ok"):
                    return post_reboot_sync
                if self.snapshot()["reboot_required"]:
                    blockers = ["Reboot-required parameters are still pending after automatic reboot"]
                    self._set_state(flight_blockers=blockers, flight_ready=False)
                    self._notify_qgc(f"Takeoff blocked: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
                    return {"ok": False, "error": blockers[0], "flight_blockers": blockers}
        else:
            log.info("Auto sync is paused; takeoff will use the currently active autopilot parameters")
            self._set_state(
                flight_blockers=[],
                flight_ready=False,
                sync_status_text="Auto sync is paused by the user",
            )

        takeoff_config = self._ensure_takeoff_configuration()
        if not takeoff_config.get("ok"):
            return takeoff_config

        arm_result = self._prepare_and_arm_vehicle()
        if not arm_result.get("ok"):
            return arm_result

        takeoff_result = self._send_takeoff()
        if takeoff_result.get("ok"):
            log.info("Takeoff command sent successfully (target altitude %.1fm)", self._resolve_takeoff_altitude())
        return takeoff_result

    def _action_land(self) -> dict:
        land_ready = self._prepare_for_land()
        if not land_ready.get("ok"):
            return land_ready

        self._set_phase("landing")
        command = self._land_command()
        action_label = "Land"
        expected_modes = {"AUTO LAND"}
        try:
            payload = self._build_land_command_payload()
        except RuntimeError as exc:
            blockers = [str(exc)]
            self._set_state(flight_blockers=blockers, flight_ready=False)
            self._notify_qgc(f"{action_label} failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
            return {"ok": False, "error": blockers[0], "flight_blockers": blockers}

        sent_at = self.autopilot.send_command_long(command, *payload)
        ack = self.autopilot.wait_for_command_ack(command, sent_at, timeout=5.0)
        messages, blockers = self._collect_recent_messages(sent_at)
        if (ack and is_ack_success(ack["result"])) or self.autopilot.wait_for_mode_text(expected_modes, timeout=6.0):
            self._set_state(last_preflight_messages=messages, flight_blockers=[], flight_ready=False)
            self._notify_qgc(f"{action_label} accepted", mavutil.mavlink.MAV_SEVERITY_NOTICE)
            return {"ok": True}
        if not ack:
            blockers = blockers or [f"No COMMAND_ACK received for {action_label.lower()} command"]
        else:
            blockers = blockers or [f"{action_label} command was {ack['result_text']}"]
        self._set_state(last_preflight_messages=messages, flight_blockers=blockers, flight_ready=False)
        self._notify_qgc(f"{action_label} failed: {blockers[0]}", mavutil.mavlink.MAV_SEVERITY_WARNING)
        return {"ok": False, "error": blockers[0], "flight_blockers": blockers}


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(
        description="PX4 Parameter Correction Software - Syncs autopilot parameters with a remote reference file"
    )
    parser.add_argument(
        "--url",
        default=DEFAULT_REFERENCE_URL,
        help=f"Reference parameter file URL (default: {DEFAULT_REFERENCE_URL})",
    )
    parser.add_argument(
        "--connection",
        default=DEFAULT_CONNECTION,
        help=f"MAVLink connection string (default: {DEFAULT_CONNECTION})",
    )
    parser.add_argument(
        "--profile",
        default=DEFAULT_SITL_PROFILE,
        choices=SUPPORTED_SITL_PROFILES,
        help=f"SITL runtime profile (default: {DEFAULT_SITL_PROFILE})",
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Enable debug logging",
    )
    args = parser.parse_args()

    setup_logging(args.verbose)
    log.info("PX4 Parameter Sync starting...")
    log.info("  Reference URL : %s", args.url)
    log.info("  Connection    : %s", args.connection)
    log.info("  SITL Profile  : %s", args.profile)

    app = ParamSyncApp(args.url, args.connection, sim_profile=args.profile)

    def signal_handler(sig, frame):
        log.info("Shutdown requested...")
        app.stop()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        app.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        log.error("Fatal error: %s", exc, exc_info=True)
        sys.exit(1)

    log.info("PX4 Parameter Sync stopped.")


if __name__ == "__main__":
    main()
