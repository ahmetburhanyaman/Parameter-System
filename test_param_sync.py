import unittest
import time
from types import SimpleNamespace

from pymavlink import mavutil

from param_sync import (
    AutopilotConnection,
    DEFAULT_TAKEOFF_ALT,
    DEFAULT_SITL_PROFILE,
    ParamSyncApp,
    QGCNotifier,
    SYNC_QGC_ERROR_SEVERITY,
    SYNC_QGC_VISIBLE_SEVERITY,
    command_result_text,
    decode_px4_mode_text,
    format_param_update_message,
    is_blocking_statustext,
)
from param_map import SafetyChecker


class ParamSyncHelperTests(unittest.TestCase):
    def test_blocking_statustext_treats_unstable_as_blocker(self):
        self.assertTrue(is_blocking_statustext("Preflight Fail: vertical velocity unstable"))

    def test_format_param_update_message_lists_changed_params(self):
        message = format_param_update_message(
            [
                {"name": "MIS_TAKEOFF_ALT", "status": "acked"},
                {"name": "COM_ARM_WO_GPS", "status": "verified"},
                {"name": "SYS_AUTOSTART", "status": "retry_ok"},
            ]
        )
        self.assertIn("Params updated", message)
        self.assertIn("3", message)

    def test_qgc_notifier_uses_vehicle_system_id_and_heartbeat(self):
        created = []

        class FakeMav:
            def __init__(self):
                self.heartbeats = []
                self.statustexts = []

            def heartbeat_send(self, *args):
                self.heartbeats.append(args)

            def statustext_send(self, *args):
                self.statustexts.append(args)

        class FakeConn:
            def __init__(self, endpoint, source_system, source_component):
                self.endpoint = endpoint
                self.source_system = source_system
                self.source_component = source_component
                self.mav = FakeMav()
                self.closed = False

            def close(self):
                self.closed = True

        original = mavutil.mavlink_connection

        def fake_connection(endpoint, source_system, source_component):
            conn = FakeConn(endpoint, source_system, source_component)
            created.append(conn)
            return conn

        mavutil.mavlink_connection = fake_connection
        try:
            notifier = QGCNotifier(endpoint="udpout:127.0.0.1:14550")
            notifier.send(mavutil.mavlink.MAV_SEVERITY_WARNING, "Param updated", system_id=7)
            notifier.send(mavutil.mavlink.MAV_SEVERITY_WARNING, "Still updated", system_id=7)
            notifier.send(mavutil.mavlink.MAV_SEVERITY_WARNING, "Other vehicle", system_id=9)
        finally:
            mavutil.mavlink_connection = original

        self.assertEqual(len(created), 2)
        self.assertEqual(created[0].source_system, 7)
        self.assertEqual(created[0].source_component, mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
        self.assertTrue(created[0].mav.heartbeats)
        self.assertEqual(len(created[0].mav.statustexts), 2)
        self.assertTrue(created[0].closed)
        self.assertEqual(created[1].source_system, 9)

    def test_param_write_blocked_while_armed(self):
        conn = AutopilotConnection("udpin:localhost:14540")
        conn._connected = True
        conn._last_heartbeat = time.time()
        conn._armed = True
        conn._last_landed_state_update = time.time()
        conn._landed_state = 1
        conn.conn = SimpleNamespace(mav=SimpleNamespace(param_set_send=lambda *args: None))

        with self.assertRaisesRegex(RuntimeError, "blocked while the vehicle is armed"):
            conn.send_param_set("MIS_TAKEOFF_ALT", 10.0, 9)

    def test_param_write_allowed_when_disarmed_and_ground_confirmed(self):
        calls = []

        def fake_send(*args):
            calls.append(args)

        conn = AutopilotConnection("udpin:localhost:14540")
        conn._connected = True
        conn._last_heartbeat = time.time()
        conn._armed = False
        conn._last_landed_state_update = time.time()
        conn._landed_state = 1
        conn._on_ground_since = time.time() - 5
        conn._disarmed_since = time.time() - 5
        conn.conn = SimpleNamespace(mav=SimpleNamespace(param_set_send=fake_send))

        conn.send_param_set("MIS_TAKEOFF_ALT", 10.0, 9)
        self.assertEqual(len(calls), 1)

    def test_param_write_blocked_until_ground_settles(self):
        conn = AutopilotConnection("udpin:localhost:14540")
        conn._connected = True
        conn._last_heartbeat = time.time()
        conn._armed = False
        conn._landed_state = 1
        conn._last_landed_state_update = time.time()
        conn._on_ground_since = time.time() - 1
        conn._disarmed_since = time.time() - 5
        conn.conn = SimpleNamespace(mav=SimpleNamespace(param_set_send=lambda *args: None))

        with self.assertRaisesRegex(RuntimeError, "remained on the ground"):
            conn.send_param_set("MIS_TAKEOFF_ALT", 10.0, 9)

    def test_param_write_blocked_until_disarm_settles(self):
        conn = AutopilotConnection("udpin:localhost:14540")
        conn._connected = True
        conn._last_heartbeat = time.time()
        conn._armed = False
        conn._landed_state = 1
        conn._last_landed_state_update = time.time()
        conn._on_ground_since = time.time() - 5
        conn._disarmed_since = time.time() - 1
        conn.conn = SimpleNamespace(mav=SimpleNamespace(param_set_send=lambda *args: None))

        with self.assertRaisesRegex(RuntimeError, "remained disarmed"):
            conn.send_param_set("MIS_TAKEOFF_ALT", 10.0, 9)

    def test_heartbeat_from_other_component_is_ignored(self):
        class FakeHeartbeat:
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            custom_mode = 0
            system_status = 0

            def get_type(self):
                return "HEARTBEAT"

            def get_srcSystem(self):
                return 1

            def get_srcComponent(self):
                return 42

        conn = AutopilotConnection("udpin:localhost:14540")
        conn.target_system = 1
        conn.target_component = 1

        conn._handle_message(FakeHeartbeat())
        self.assertFalse(conn.armed)

    def test_heartbeat_ok_uses_recent_vehicle_messages(self):
        conn = AutopilotConnection("udpin:localhost:14540")
        conn._connected = True
        conn._last_heartbeat = time.time() - 30
        conn._last_vehicle_message = time.time()

        self.assertTrue(conn.heartbeat_ok)

    def test_decode_px4_vtol_takeoff_mode(self):
        custom_mode = (4 << 16) | (10 << 24)
        self.assertEqual(decode_px4_mode_text(custom_mode), "AUTO VTOL TAKEOFF")

    def test_command_result_text(self):
        self.assertEqual(
            command_result_text(mavutil.mavlink.MAV_RESULT_DENIED),
            "denied",
        )

    def test_blocking_statustext_detection(self):
        self.assertTrue(is_blocking_statustext("PREFLIGHT FAIL: EKF HIGH IMU ACCEL BIAS"))
        self.assertTrue(is_blocking_statustext("Arming denied: Resolve system health failures first"))
        self.assertTrue(is_blocking_statustext("Preflight Fail: Battery unhealthy"))
        self.assertFalse(is_blocking_statustext("Takeoff command accepted"))

    def test_sitl_safety_checker_blocks_hardware_calibration_params(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check("CAL_ACC0_XSCALE", 0.98, 9)

        self.assertEqual(action, "block")
        self.assertIn("simulator defaults", reason)

    def test_sitl_safety_checker_blocks_rc_reverse_and_estimator_source_params(self):
        checker = SafetyChecker("gz_standard_vtol")

        rc_action, rc_reason = checker.check("RC1_REV", -1, 6)
        ekf_action, ekf_reason = checker.check("EKF2_HGT_REF", 0, 6)

        self.assertEqual(rc_action, "block")
        self.assertIn("simulator defaults", rc_reason)
        self.assertEqual(ekf_action, "block")
        self.assertIn("simulator", ekf_reason.lower())

    def test_app_snapshot_contains_dashboard_fields(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        snapshot = app.snapshot()

        self.assertEqual(snapshot["sim_profile"], DEFAULT_SITL_PROFILE)
        self.assertIn("flight_action_phase", snapshot)
        self.assertIn("last_command_ack", snapshot)
        self.assertIn("takeoff_altitude", snapshot)
        self.assertIn("relative_altitude_m", snapshot)
        self.assertFalse(snapshot["auto_sync_enabled"])
        self.assertIn("sync_status_text", snapshot)
        self.assertIn("paused", snapshot["sync_status_text"].lower())
        self.assertIn("takeoff_behavior", snapshot)
        self.assertIn("gz_gui_running", snapshot)
        self.assertIn("filtered_count", snapshot)
        self.assertIn("filtered_params", snapshot)
        self.assertIn("filtered_summary", snapshot)
        self.assertIn("filtered_groups", snapshot)
        self.assertIn("source_filtered_count", snapshot)
        self.assertIn("source_filtered_params", snapshot)
        self.assertIn("source_filtered_summary", snapshot)
        self.assertIn("source_filtered_groups", snapshot)
        self.assertIn("safety_filters_enabled", snapshot)
        self.assertIn("server_sync_policy", snapshot)
        self.assertIn("local_owned_params", snapshot)
        self.assertIn("recent_events", snapshot)
        self.assertIn("event_dedupe_state", snapshot)
        self.assertIn("version_summary", snapshot)
        self.assertIn("stock_defaults_source", snapshot)
        self.assertIn("reset_mode_text", snapshot)

    def test_request_auto_sync_pause_and_resume(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")

        paused = app.request_auto_sync(False)
        self.assertTrue(paused["ok"])
        self.assertFalse(app.snapshot()["auto_sync_enabled"])
        self.assertIn("paused", app.snapshot()["sync_status_text"].lower())

        resumed = app.request_auto_sync(True)
        self.assertTrue(resumed["ok"])
        self.assertTrue(app.snapshot()["auto_sync_enabled"])
        self.assertIn("enabled", app.snapshot()["sync_status_text"].lower())

    def test_request_safety_filters_updates_mode(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")

        disabled = app.request_safety_filters(False)
        self.assertTrue(disabled["ok"])
        self.assertFalse(app.snapshot()["safety_filters_enabled"])
        self.assertEqual(app.snapshot()["server_sync_policy"], "disabled by operator")

        enabled = app.request_safety_filters(True)
        self.assertTrue(enabled["ok"])
        self.assertTrue(app.snapshot()["safety_filters_enabled"])
        self.assertEqual(app.snapshot()["server_sync_policy"], "allowlist-first")

    def test_handle_reference_change_auto_applies_when_ground_safe(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app._auto_sync_enabled = True
        app.autopilot.parameter_write_blocker = lambda: None
        calls = []
        app._do_sync = lambda reason="manual": calls.append(reason) or {"ok": True, "changed": True}

        app._handle_reference_change(reason="poll")

        self.assertEqual(calls, ["poll"])
        snapshot = app.snapshot()
        self.assertFalse(snapshot["deferred"])
        self.assertIn("auto sync is applying", snapshot["sync_status_text"].lower())

    def test_handle_reference_change_defers_and_notifies_qgc_while_airborne(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app._auto_sync_enabled = True
        app.autopilot.parameter_write_blocker = lambda: "Parameter sync is blocked while the vehicle is armed"
        sent = []
        app.qgc_notifier.send = lambda severity, text, system_id=None, component_id=None: sent.append((severity, text))

        app._handle_reference_change(reason="poll")

        snapshot = app.snapshot()
        self.assertTrue(snapshot["deferred"])
        self.assertIn("retry after landing", snapshot["sync_status_text"].lower())
        self.assertTrue(any(severity == SYNC_QGC_ERROR_SEVERITY and text == "Param update deferred: vehicle airborne" for severity, text in sent))

    def test_app_notifier_uses_autopilot_system_id(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        calls = []
        app.autopilot.target_system = 12
        app.qgc_notifier.send = lambda severity, text, system_id=None, component_id=None: calls.append(
            (severity, text, system_id, component_id)
        )

        app._notify_qgc("Param updated", mavutil.mavlink.MAV_SEVERITY_WARNING)

        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0][2], 12)

    def test_vtol_profile_uses_multicopter_takeoff_and_land_commands(self):
        app = ParamSyncApp(
            "https://example.com/reference.params",
            "udpin:localhost:14540",
            sim_profile="gz_standard_vtol",
        )
        self.assertEqual(app._takeoff_command(), mavutil.mavlink.MAV_CMD_NAV_TAKEOFF)
        self.assertEqual(app._land_command(), mavutil.mavlink.MAV_CMD_NAV_LAND)

    def test_vtol_takeoff_payload_uses_px4_default_relative_takeoff_logic(self):
        app = ParamSyncApp(
            "https://example.com/reference.params",
            "udpin:localhost:14540",
            sim_profile="gz_standard_vtol",
        )

        payload, target_altitude = app._build_takeoff_command_payload()

        self.assertTrue(payload[4] != payload[4])
        self.assertTrue(payload[5] != payload[5])
        self.assertTrue(payload[6] != payload[6])
        self.assertAlmostEqual(target_altitude, DEFAULT_TAKEOFF_ALT, places=3)

    def test_vtol_takeoff_payload_does_not_require_position(self):
        app = ParamSyncApp(
            "https://example.com/reference.params",
            "udpin:localhost:14540",
            sim_profile="gz_standard_vtol",
        )

        payload, target_altitude = app._build_takeoff_command_payload()
        self.assertEqual(payload[:3], [0.0, 0.0, 0.0])
        self.assertAlmostEqual(target_altitude, DEFAULT_TAKEOFF_ALT, places=3)

    def test_land_payload_defaults_to_empty_command_params(self):
        app = ParamSyncApp(
            "https://example.com/reference.params",
            "udpin:localhost:14540",
            sim_profile="gz_standard_vtol",
        )

        payload = app._build_land_command_payload()

        self.assertEqual(payload, [0.0] * 7)

    def test_do_sync_defers_while_vehicle_is_airborne(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.reference._params = {"MIS_TAKEOFF_ALT": (10.0, 9)}
        app.autopilot._connected = True
        app.autopilot._last_heartbeat = time.time()
        app.autopilot._armed = True
        app.autopilot._landed_state = 4
        app.autopilot._last_landed_state_update = time.time()
        sent_messages = []
        app.qgc_notifier.send = lambda severity, text, system_id=None, component_id=None: sent_messages.append((severity, text))

        app.synchronizer.sync_batch = lambda *args, **kwargs: self.fail("sync_batch should not be called")

        result = app._do_sync(reason="manual")
        self.assertTrue(result["ok"])
        self.assertTrue(result["deferred"])
        self.assertIn("armed", result["error"].lower())
        self.assertTrue(app.snapshot()["deferred"])
        self.assertTrue(any(text == "Param update deferred: vehicle airborne" and severity == SYNC_QGC_ERROR_SEVERITY for severity, text in sent_messages))

    def test_do_sync_refuses_write_path_until_ground_settles(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.reference._params = {"MIS_TAKEOFF_ALT": (10.0, 9)}
        app.autopilot._connected = True
        app.autopilot._last_heartbeat = time.time()
        app.autopilot._armed = False
        app.autopilot._landed_state = 1
        app.autopilot._last_landed_state_update = time.time()
        app.autopilot._on_ground_since = time.time() - 1
        app.autopilot._disarmed_since = time.time() - 5

        app.synchronizer.sync_batch = lambda *args, **kwargs: self.fail("sync_batch should not be called")

        result = app._do_sync(reason="manual")
        self.assertFalse(result["ok"])
        self.assertIn("ground", result["error"].lower())

    def test_do_sync_reports_filtered_server_params_without_writing(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.reference._params = {
            "SYS_AUTOSTART": (1040, 6),
            "RTL_RETURN_ALT": (50.0, 9),
        }
        app.autopilot._connected = True
        app.autopilot._last_heartbeat = time.time()
        app.autopilot._armed = False
        app.autopilot._landed_state = 1
        app.autopilot._last_landed_state_update = time.time()
        app.autopilot._on_ground_since = time.time() - 5
        app.autopilot._disarmed_since = time.time() - 5
        app.autopilot._params = {"RTL_RETURN_ALT": (45.0, 9)}
        app._ap_version = "1.17"
        sent_messages = []
        app.qgc_notifier.send = lambda severity, text, system_id=None, component_id=None: sent_messages.append(text)
        app.synchronizer.sync_batch = lambda diff, should_cancel=None: SimpleNamespace(
            acked=1,
            verified=1,
            retry_success=0,
            failed=0,
            total=1,
            elapsed=0.5,
            batch_delay_ms=3.0,
            details=[{"name": "RTL_RETURN_ALT", "status": "verified", "ref_val": 50.0, "ap_val": 50.0}],
            cancelled=False,
        )

        result = app._do_sync(reason="manual")

        self.assertTrue(result["ok"])
        snapshot = app.snapshot()
        self.assertEqual(snapshot["filtered_count"], 0)
        self.assertEqual(snapshot["source_filtered_count"], 1)
        self.assertTrue(any("SYS_AUTOSTART" in item for item in snapshot["source_filtered_params"]))
        self.assertEqual(snapshot["source_filtered_groups"][0]["label"], "Airframe identity")
        self.assertEqual(snapshot["last_diff_count"], 1)
        self.assertIn("Sync started", sent_messages)
        self.assertTrue(any(msg.startswith("Reference scoped:") for msg in sent_messages))
        self.assertTrue(any(msg.startswith("Params updated:") for msg in sent_messages))
        self.assertIn("Sync complete", sent_messages)
        self.assertTrue(any(event["title"] == "Sync complete" for event in snapshot["recent_events"]))

    def test_do_sync_with_safety_filters_disabled_skips_scope_filtering(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.request_safety_filters(False)
        app.reference._params = {
            "SYS_AUTOSTART": (1040, 6),
            "RTL_RETURN_ALT": (50.0, 9),
        }
        app.autopilot._connected = True
        app.autopilot._last_heartbeat = time.time()
        app.autopilot._armed = False
        app.autopilot._landed_state = 1
        app.autopilot._last_landed_state_update = time.time()
        app.autopilot._on_ground_since = time.time() - 5
        app.autopilot._disarmed_since = time.time() - 5
        app.autopilot._params = {"RTL_RETURN_ALT": (45.0, 9), "SYS_AUTOSTART": (4004, 6)}
        app._ap_version = "1.17"

        captured = {}

        def fake_sync(diff, should_cancel=None):
            captured["diff"] = diff
            return SimpleNamespace(
                acked=len(diff),
                verified=len(diff),
                retry_success=0,
                failed=0,
                total=len(diff),
                elapsed=0.5,
                batch_delay_ms=3.0,
                details=[],
                cancelled=False,
            )

        app.synchronizer.sync_batch = fake_sync

        result = app._do_sync(reason="manual")

        self.assertTrue(result["ok"])
        names = {name for name, _, _ in captured["diff"]}
        self.assertIn("RTL_RETURN_ALT", names)
        self.assertEqual(app.snapshot()["source_filtered_count"], 0)
        self.assertEqual(app.snapshot()["filtered_count"], 0)

    def test_do_sync_uses_visible_severity_for_sync_lifecycle_messages(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.reference._params = {"RTL_RETURN_ALT": (50.0, 9)}
        app.autopilot._connected = True
        app.autopilot._last_heartbeat = time.time()
        app.autopilot._armed = False
        app.autopilot._landed_state = 1
        app.autopilot._last_landed_state_update = time.time()
        app.autopilot._on_ground_since = time.time() - 5
        app.autopilot._disarmed_since = time.time() - 5
        app.autopilot._params = {"RTL_RETURN_ALT": (45.0, 9)}
        app._ap_version = "1.17"
        sent = []
        app.qgc_notifier.send = lambda severity, text, system_id=None, component_id=None: sent.append((severity, text))
        app.synchronizer.sync_batch = lambda diff, should_cancel=None: SimpleNamespace(
            acked=1,
            verified=1,
            retry_success=0,
            failed=0,
            total=1,
            elapsed=0.5,
            batch_delay_ms=3.0,
            details=[{"name": "RTL_RETURN_ALT", "status": "verified", "ref_val": 50.0, "ap_val": 50.0}],
            cancelled=False,
        )

        result = app._do_sync(reason="manual")

        self.assertTrue(result["ok"])
        visible_messages = {text: severity for severity, text in sent}
        self.assertEqual(visible_messages["Sync started"], SYNC_QGC_VISIBLE_SEVERITY)
        self.assertEqual(visible_messages["Sync complete"], SYNC_QGC_VISIBLE_SEVERITY)
        updated = next(severity for severity, text in sent if text.startswith("Params updated:"))
        self.assertEqual(updated, SYNC_QGC_VISIBLE_SEVERITY)

    def test_sync_event_dedupe_suppresses_identical_qgc_messages(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        sent = []
        app.qgc_notifier.send = lambda severity, text, system_id=None, component_id=None: sent.append((severity, text))

        app._emit_sync_event("info", "Sync started", "Sync started", "Cycle A", dedupe_key="sync-start")
        app._emit_sync_event("info", "Sync started", "Sync started", "Cycle A", dedupe_key="sync-start")

        snapshot = app.snapshot()
        self.assertEqual(len(sent), 1)
        self.assertEqual(snapshot["recent_events"][0]["qgc_sent"], False)
        self.assertEqual(snapshot["recent_events"][1]["qgc_sent"], True)

    def test_reset_stock_uses_clean_local_restart(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._armed = False
        app.autopilot._landed_state = 1
        app._restart_local_sitl = lambda clean_state=False, stock_reset=False: {
            "ok": True,
            "clean_state": clean_state,
            "stock_reset": stock_reset,
        }

        result = app._action_reset_stock()

        self.assertTrue(result["ok"])
        self.assertTrue(result["clean_state"])
        self.assertTrue(result["stock_reset"])

    def test_restart_clean_rejected_while_armed(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._armed = True
        app.autopilot._landed_state = 1

        result = app._action_restart_clean()
        self.assertFalse(result["ok"])
        self.assertIn("disarmed", result["error"].lower())

    def test_force_restart_clean_calls_local_restart_even_if_armed(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._armed = True
        app._restart_local_sitl = lambda clean_state=False: {"ok": True, "clean_state": clean_state}

        result = app._action_force_restart_clean()
        self.assertTrue(result["ok"])
        self.assertTrue(result["clean_state"])

    def test_submit_action_can_request_sync_cancel(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")

        result = app.submit_action("force_restart_clean", timeout=0.01, cancel_sync=True)
        self.assertFalse(result["ok"])
        self.assertTrue(app._cancel_sync_requested)

    def test_open_gz_gui_uses_sitl_manager(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540", sitl_manager="/tmp/fake")
        app._run_sitl_manager = lambda *args: SimpleNamespace(returncode=0, stdout="ok", stderr="")

        result = app._action_open_gz_gui()
        self.assertTrue(result["ok"])

    def test_restart_local_sitl_clean_uses_full_reset(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540", sitl_manager="/tmp/fake")
        calls = []

        def fake_run(*args):
            calls.append(args)
            return SimpleNamespace(returncode=0, stdout="ok", stderr="")

        app._run_sitl_manager = fake_run
        app._connect_and_prime = lambda fetch_params=True: None

        result = app._restart_local_sitl(clean_state=True)

        self.assertTrue(result["ok"])
        self.assertEqual(calls[0], ("full-reset", app._sim_profile))

    def test_connect_and_prime_can_skip_param_fetch(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._params = {"MIS_TAKEOFF_ALT": (10.0, 9)}
        calls = []
        app.autopilot.connect = lambda: calls.append("connect")
        app.autopilot.fetch_all_params = lambda *args, **kwargs: self.fail("fetch_all_params should not be called")

        app._connect_and_prime(fetch_params=False)

        self.assertEqual(calls, ["connect"])

    def test_land_accepts_mode_change_without_ack(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._armed = True
        app.autopilot._landed_state = 2
        app.autopilot.send_command_long = lambda *args: time.time()
        app.autopilot.wait_for_command_ack = lambda *args, **kwargs: None
        app.autopilot.wait_for_mode_text = lambda *args, **kwargs: True
        app._collect_recent_messages = lambda *args, **kwargs: ([], [])

        result = app._action_land()

        self.assertTrue(result["ok"])
        self.assertEqual(app.snapshot()["flight_blockers"], [])

    def test_land_is_blocked_while_vehicle_is_already_on_ground(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._armed = False
        app.autopilot._landed_state = 1

        result = app._action_land()

        self.assertFalse(result["ok"])
        self.assertIn("already on the ground", result["error"].lower())

    def test_land_is_allowed_once_takeoff_has_left_ground(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        app.autopilot._armed = True
        app.autopilot._landed_state = 3
        app.autopilot._custom_mode = (4 << 16) | (2 << 24)
        app.autopilot._home_lat = 1.0
        app.autopilot._home_lon = 1.0
        app.autopilot._home_alt_m = 10.0
        app.autopilot._global_lat = 1.0
        app.autopilot._global_lon = 1.0
        app.autopilot._global_alt_m = 10.7
        app.autopilot._last_home_position_update = time.time()
        app.autopilot._last_global_position_update = time.time()
        app.autopilot.send_command_long = lambda *args: time.time()
        app.autopilot.wait_for_command_ack = lambda *args, **kwargs: {
            "command": mavutil.mavlink.MAV_CMD_NAV_LAND,
            "result": mavutil.mavlink.MAV_RESULT_ACCEPTED,
            "result_text": "accepted",
            "timestamp": time.time(),
        }
        app._collect_recent_messages = lambda *args, **kwargs: ([], [])

        result = app._action_land()

        self.assertTrue(result["ok"])

    def test_vtol_land_uses_land_command(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540", sim_profile="gz_standard_vtol")
        app.autopilot._armed = True
        app.autopilot._landed_state = 2
        calls = []

        def fake_send(command, *params):
            calls.append((command, params))
            return time.time()

        def fake_ack(command, *args, **kwargs):
            return {
                "command": command,
                "result": mavutil.mavlink.MAV_RESULT_ACCEPTED,
                "result_text": "accepted",
                "timestamp": time.time(),
            }

        app.autopilot.send_command_long = fake_send
        app.autopilot.wait_for_command_ack = fake_ack
        app.autopilot.wait_for_mode_text = lambda modes, timeout=0: True
        app._collect_recent_messages = lambda *args, **kwargs: ([], [])

        result = app._action_land()

        self.assertTrue(result["ok"])
        self.assertEqual(calls[0][0], mavutil.mavlink.MAV_CMD_NAV_LAND)

    def test_ensure_takeoff_configuration_keeps_stock_airframe_defaults(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540", sim_profile="gz_standard_vtol")
        app.autopilot._params = {
            "MIS_TAKEOFF_ALT": (10.0, 9),
        }

        result = app._ensure_takeoff_configuration()

        self.assertTrue(result["ok"])
        self.assertEqual(result["changed"], [])
        self.assertEqual(app.snapshot()["takeoff_altitude"], 10.0)

    def test_prepare_and_arm_vehicle_retries_temporarily_rejected_health_issue(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        prearm_calls = []
        arm_calls = []
        wait_calls = []

        app._run_prearm_checks = lambda: prearm_calls.append("prearm") or {"ok": True}

        def fake_arm():
            arm_calls.append("arm")
            if len(arm_calls) == 1:
                return {
                    "ok": False,
                    "error": "Arm command was temporarily_rejected",
                    "flight_blockers": ["Preflight Fail: vertical velocity unstable"],
                }
            return {"ok": True}

        app._arm_vehicle = fake_arm
        app._wait_for_health_settle = lambda timeout=0: wait_calls.append(timeout) or {"ok": True}

        result = app._prepare_and_arm_vehicle()

        self.assertTrue(result["ok"])
        self.assertEqual(len(prearm_calls), 2)
        self.assertEqual(len(arm_calls), 2)
        self.assertEqual(len(wait_calls), 1)

    def test_prepare_and_arm_vehicle_stops_on_non_retryable_failure(self):
        app = ParamSyncApp("https://example.com/reference.params", "udpin:localhost:14540")
        prearm_calls = []
        arm_calls = []
        wait_calls = []

        app._run_prearm_checks = lambda: prearm_calls.append("prearm") or {"ok": True}
        app._arm_vehicle = lambda: arm_calls.append("arm") or {
            "ok": False,
            "error": "Arm command was denied",
            "flight_blockers": ["Arm command was denied"],
        }
        app._wait_for_health_settle = lambda timeout=0: wait_calls.append(timeout) or {"ok": True}

        result = app._prepare_and_arm_vehicle()

        self.assertFalse(result["ok"])
        self.assertEqual(len(prearm_calls), 1)
        self.assertEqual(len(arm_calls), 1)
        self.assertEqual(wait_calls, [])


if __name__ == "__main__":
    unittest.main()
