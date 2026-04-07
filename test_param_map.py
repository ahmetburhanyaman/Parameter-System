import unittest

from param_map import RuntimeProfileAdapter, SafetyChecker


class RuntimeProfileAdapterTests(unittest.TestCase):
    def test_maps_gz_standard_vtol_autostart(self):
        adapter = RuntimeProfileAdapter("gz_standard_vtol")
        params = {"SYS_AUTOSTART": (1040, 6)}

        adapted = adapter.adapt(params)

        self.assertEqual(adapted["SYS_AUTOSTART"], (4004, 6))
        self.assertEqual(adapter.stats["runtime_profile"], 1)
        self.assertEqual(adapter.get_mapping_report()[0]["action"], "runtime_profile")

    def test_maps_sih_standard_vtol_autostart(self):
        adapter = RuntimeProfileAdapter("sih_standard_vtol")
        params = {"SYS_AUTOSTART": (1040, 6)}

        adapted = adapter.adapt(params)

        self.assertEqual(adapted["SYS_AUTOSTART"], (10043, 6))

    def test_leaves_other_values_unchanged(self):
        adapter = RuntimeProfileAdapter("gz_standard_vtol")
        params = {"SYS_AUTOSTART": (4004, 6)}

        adapted = adapter.adapt(params)

        self.assertEqual(adapted["SYS_AUTOSTART"], (4004, 6))
        self.assertEqual(adapter.stats["runtime_profile"], 0)


class SafetyCheckerTests(unittest.TestCase):
    def test_cbrk_flightterm_blocked(self):
        checker = SafetyChecker()

        action, reason = checker.check("CBRK_FLIGHTTERM", 0, 6)

        self.assertEqual(action, "block")
        self.assertIn("circuit breaker", reason.lower())

    def test_rollrate_p_out_of_range_blocked(self):
        checker = SafetyChecker()

        action, reason = checker.check("MC_ROLLRATE_P", 0.6, 9)

        self.assertEqual(action, "block")
        self.assertIn("outside safe range", reason)

    def test_rollrate_p_in_range_allowed(self):
        checker = SafetyChecker()

        action, reason = checker.check("MC_ROLLRATE_P", 0.15, 9)

        self.assertEqual(action, "allow")
        self.assertEqual(reason, "")

    def test_gf_action_5_blocked(self):
        checker = SafetyChecker()

        action, reason = checker.check_server_param("GF_ACTION", 5, 6)

        self.assertEqual(action, "block")
        self.assertIn("geofence action", reason.lower())

    def test_com_arm_wo_gps_warns_in_general_safety(self):
        checker = SafetyChecker()

        action, reason = checker.check("COM_ARM_WO_GPS", 1, 6)

        self.assertEqual(action, "warn")
        self.assertIn("safety-sensitive", reason.lower())

    def test_sitl_and_general_blocks_coexist(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check("CAL_ACC0_XSCALE", 0.98, 9)

        self.assertEqual(action, "block")
        self.assertIn("simulator defaults", reason)

    def test_server_sync_blocks_local_owned_prefixes(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check_server_param("VT_F_TRANS_DUR", 1.0, 9)

        self.assertEqual(action, "block")
        self.assertIn("local-owned", reason.lower())

    def test_server_sync_blocks_local_owned_exact_params(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check_server_param("MIS_TAKEOFF_ALT", 10.0, 9)

        self.assertEqual(action, "block")
        self.assertIn("local-owned", reason.lower())

    def test_server_sync_filters_params_outside_allowlist(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check_server_param("COM_OBL_RC_ACT", 0, 6)

        self.assertEqual(action, "block")
        self.assertIn("allowlist", reason.lower())

    def test_server_sync_allows_safe_allowlist_params(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check_server_param("RTL_RETURN_ALT", 60.0, 9)

        self.assertEqual(action, "allow")
        self.assertEqual(reason, "")

    def test_server_sync_warns_for_allowlisted_warn_only_params(self):
        checker = SafetyChecker("gz_standard_vtol")

        action, reason = checker.check_server_param("COM_LOW_BAT_ACT", 0, 6)

        self.assertEqual(action, "warn")
        self.assertIn("safety-sensitive", reason.lower())

    def test_filter_params_removes_local_owned_and_non_allowlisted(self):
        checker = SafetyChecker("gz_standard_vtol")
        params = {
            "SYS_AUTOSTART": (1040, 6),
            "RTL_RETURN_ALT": (55.0, 9),
            "COM_OBL_RC_ACT": (0, 6),
        }

        filtered, violations = checker.filter_params(params)

        self.assertEqual(filtered, {"RTL_RETURN_ALT": (55.0, 9)})
        self.assertEqual({item["name"] for item in violations}, {"SYS_AUTOSTART", "COM_OBL_RC_ACT"})
        self.assertTrue(all(item["action"] == "filtered" for item in violations))

    def test_filter_diff_filters_version_mapped_local_owned_param(self):
        checker = SafetyChecker("gz_standard_vtol")
        diff = [("SYS_AUTOSTART", 4004, 6), ("RTL_RETURN_ALT", 45.0, 9)]

        safe_diff, violations = checker.filter_diff(diff)

        self.assertEqual(safe_diff, [("RTL_RETURN_ALT", 45.0, 9)])
        self.assertEqual(len(violations), 1)
        self.assertEqual(violations[0]["name"], "SYS_AUTOSTART")
        self.assertEqual(violations[0]["action"], "filtered")


if __name__ == "__main__":
    unittest.main()
