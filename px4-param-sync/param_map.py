#!/usr/bin/env python3
"""
PX4 Parameter Version Compatibility Layer

Bi-directional parameter translation between PX4 firmware versions (v1.13 - v1.17+).
Includes safety checks, reboot detection, and comprehensive version transition mappings.

Architecture:
  - Version transitions are defined as ordered chains (v1.13→v1.14→v1.15→v1.16→v1.17)
  - Forward translation: old version → new version (rename, split, value_transform)
  - Reverse translation: new version → old version (reverse rename, merge, reverse transform)
  - Automatic version detection from parameter sets

Sources:
  - PX4 Release Notes: https://docs.px4.io/main/en/releases/
  - EKF2 Migration: https://discuss.px4.io/t/ekf2-aid-masksetting-after-px4-v1-14-0/40225
  - L1→NPFG: https://github.com/PX4/PX4-Autopilot/pull/19603
  - Airframe Versioning: https://github.com/PX4/PX4-Autopilot/pull/11760
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

log = logging.getLogger("param_map")

# ---------------------------------------------------------------------------
# Supported PX4 versions (ordered)
# ---------------------------------------------------------------------------
SUPPORTED_VERSIONS = ["1.13", "1.14", "1.15", "1.16", "1.17"]

# ---------------------------------------------------------------------------
# Supported SITL runtime profiles
# ---------------------------------------------------------------------------
SUPPORTED_SITL_PROFILES = ["gz_standard_vtol", "sih_standard_vtol"]

# ---------------------------------------------------------------------------
# MAVLink parameter type codes
# ---------------------------------------------------------------------------
MAV_PARAM_TYPE_INT32 = 6
MAV_PARAM_TYPE_REAL32 = 9


# ---------------------------------------------------------------------------
# ParamChange data structure
# ---------------------------------------------------------------------------
@dataclass
class ParamChange:
    """Describes a single parameter change between two PX4 versions."""
    old_name: str
    new_name: Optional[str] = None          # None = removed
    change_type: str = "removed"            # rename | split | removed | value_transform
    value_transform_forward: Optional[Callable] = None
    value_transform_reverse: Optional[Callable] = None
    split_targets: Optional[list[dict]] = None
    reason: str = ""
    requires_reboot: bool = False
    version: str = ""


# ===========================================================================
# EKF2_AID_MASK bitmask decomposition functions (v1.13 → v1.14)
# ===========================================================================

def _extract_gps_ctrl(aid_mask_val) -> int:
    """EKF2_AID_MASK bits 0,6 → EKF2_GPS_CTRL bitmask.
    Bit 0: GPS pos/vel → GPS lon(1) + lat(2) + vel(4) = 7
    Bit 6: GPS yaw → bit 3 = 8
    """
    mask = int(aid_mask_val)
    ctrl = 0
    if mask & (1 << 0):   # GPS position/velocity
        ctrl |= 0x07      # lon + lat + vel
    if mask & (1 << 6):   # GPS yaw
        ctrl |= 0x08
    return ctrl


def _inject_gps_ctrl(gps_ctrl_val) -> int:
    """Reverse: EKF2_GPS_CTRL → EKF2_AID_MASK bits 0,6."""
    ctrl = int(gps_ctrl_val)
    mask = 0
    if ctrl & 0x07:       # any of lon/lat/vel
        mask |= (1 << 0)
    if ctrl & 0x08:       # GPS yaw
        mask |= (1 << 6)
    return mask


def _extract_ev_ctrl(aid_mask_val) -> int:
    """EKF2_AID_MASK bits 3,4,5 → EKF2_EV_CTRL bitmask.
    Bit 3: EV position → EV_CTRL bit 0
    Bit 4: EV yaw → EV_CTRL bit 2
    Bit 5: EV velocity → EV_CTRL bit 1
    """
    mask = int(aid_mask_val)
    ctrl = 0
    if mask & (1 << 3):   # EV position
        ctrl |= 0x01
    if mask & (1 << 5):   # EV velocity
        ctrl |= 0x02
    if mask & (1 << 4):   # EV yaw
        ctrl |= 0x04
    return ctrl


def _inject_ev_ctrl(ev_ctrl_val) -> int:
    """Reverse: EKF2_EV_CTRL → EKF2_AID_MASK bits 3,4,5."""
    ctrl = int(ev_ctrl_val)
    mask = 0
    if ctrl & 0x01:       # EV position
        mask |= (1 << 3)
    if ctrl & 0x02:       # EV velocity
        mask |= (1 << 5)
    if ctrl & 0x04:       # EV yaw
        mask |= (1 << 4)
    return mask


def _extract_of_ctrl(aid_mask_val) -> int:
    """EKF2_AID_MASK bit 1 → EKF2_OF_CTRL."""
    return 1 if (int(aid_mask_val) & (1 << 1)) else 0


def _inject_of_ctrl(of_ctrl_val) -> int:
    """Reverse: EKF2_OF_CTRL → EKF2_AID_MASK bit 1."""
    return (1 << 1) if int(of_ctrl_val) else 0


# ===========================================================================
# EKF2_HGT_MODE → EKF2_HGT_REF value mapping
# ===========================================================================

_HGT_MODE_TO_REF = {0: 0, 1: 1, 2: 2, 3: 3}  # baro=0, GPS=1, range=2, vision=3
_HGT_REF_TO_MODE = {v: k for k, v in _HGT_MODE_TO_REF.items()}


def _map_hgt_mode_to_ref(val) -> int:
    return _HGT_MODE_TO_REF.get(int(val), 0)


def _map_hgt_ref_to_mode(val) -> int:
    return _HGT_REF_TO_MODE.get(int(val), 0)


# ===========================================================================
# VERSION TRANSITION TABLES
# ===========================================================================

# ---------------------------------------------------------------------------
# v1.13 → v1.14
# ---------------------------------------------------------------------------
TRANSITION_1_13_TO_1_14: list[ParamChange] = [
    # ===================== EKF2 CRITICAL (fixes EKF/GPS errors) =====================
    ParamChange(
        old_name="EKF2_AID_MASK",
        new_name=None,
        change_type="split",
        split_targets=[
            {"name": "EKF2_GPS_CTRL", "extract_forward": _extract_gps_ctrl,
             "inject_reverse": _inject_gps_ctrl, "type": MAV_PARAM_TYPE_INT32},
            {"name": "EKF2_EV_CTRL", "extract_forward": _extract_ev_ctrl,
             "inject_reverse": _inject_ev_ctrl, "type": MAV_PARAM_TYPE_INT32},
            {"name": "EKF2_OF_CTRL", "extract_forward": _extract_of_ctrl,
             "inject_reverse": _inject_of_ctrl, "type": MAV_PARAM_TYPE_INT32},
        ],
        reason="Bitmask split into individual sensor control params in v1.14",
        requires_reboot=True,
        version="1.14",
    ),
    ParamChange(
        old_name="EKF2_HGT_MODE",
        new_name="EKF2_HGT_REF",
        change_type="value_transform",
        value_transform_forward=_map_hgt_mode_to_ref,
        value_transform_reverse=_map_hgt_ref_to_mode,
        reason="Height mode enum remapped in v1.14",
        requires_reboot=True,
        version="1.14",
    ),
    ParamChange(
        old_name="EKF2_RNG_AID",
        new_name="EKF2_RNG_CTRL",
        change_type="value_transform",
        value_transform_forward=lambda v: 1 if int(v) == 1 else 0,
        value_transform_reverse=lambda v: 1 if int(v) >= 1 else 0,
        reason="Range aid bool → range control enum in v1.14",
        version="1.14",
    ),
    # EKF2 - Removed (automatic in v1.14+)
    ParamChange("EKF2_MULTI_IMU", reason="IMU selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_MULTI_MAG", reason="MAG selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_SEL_ERR_RED", reason="Sensor selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_SEL_IMU_ACC", reason="Sensor selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_SEL_IMU_ANG", reason="Sensor selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_SEL_IMU_RAT", reason="Sensor selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_SEL_IMU_VEL", reason="Sensor selection automatic in v1.14", version="1.14"),
    ParamChange("EKF2_TERR_MASK", reason="Terrain estimation restructured in v1.14", version="1.14"),
    ParamChange("EKF2_WIND_NOISE", reason="Replaced by EKF2_WIND_NSD in v1.14", version="1.14"),
    ParamChange("EKF2_MAG_YAWLIM", reason="Mag usage automatic in v1.14", version="1.14"),
    ParamChange("EKF2_REQ_FIXTYPE", reason="GPS quality checks restructured in v1.14", version="1.14"),
    # EKF2 GPS position - Retained (no change needed, but listed for completeness)
    # EKF2_GPS_DELAY, EKF2_GPS_POS_X/Y/Z still exist in v1.14+

    # ===================== Calibration =====================
    ParamChange("CAL_MAG_ROT_AUTO", reason="Mag rotation automatic in v1.14", version="1.14"),

    # ===================== System =====================
    ParamChange("SYS_CTRL_ALLOC", reason="Dynamic control allocation default in v1.14", version="1.14"),

    # ===================== PWM =====================
    ParamChange("PWM_AUX_RATE", reason="Dynamic actuator framework in v1.14", version="1.14"),
    ParamChange("PWM_MAIN_RATE", reason="Dynamic actuator framework in v1.14", version="1.14"),

    # ===================== Arming EKF checks (consolidated) =====================
    ParamChange("COM_ARM_EKF_HGT", reason="Preflight checks consolidated in v1.14", version="1.14"),
    ParamChange("COM_ARM_EKF_POS", reason="Preflight checks consolidated in v1.14", version="1.14"),
    ParamChange("COM_ARM_EKF_VEL", reason="Preflight checks consolidated in v1.14", version="1.14"),
    ParamChange("COM_ARM_EKF_YAW", reason="Preflight checks consolidated in v1.14", version="1.14"),
]

# ---------------------------------------------------------------------------
# v1.14 → v1.15
# ---------------------------------------------------------------------------
TRANSITION_1_14_TO_1_15: list[ParamChange] = [
    # ===================== Estimator selection =====================
    ParamChange(
        old_name="SYS_MC_EST_GROUP",
        new_name="EKF2_EN",
        change_type="value_transform",
        value_transform_forward=lambda v: 1 if int(v) == 2 else 0,
        value_transform_reverse=lambda v: 2 if int(v) == 1 else 1,
        reason="Central estimator selection split into individual enable params",
        requires_reboot=True,
        version="1.15",
    ),

    # ===================== Airspeed =====================
    ParamChange(
        old_name="CBRK_AIRSPD_CHK",
        new_name="SYS_HAS_NUM_ASPD",
        change_type="value_transform",
        value_transform_forward=lambda v: 0 if int(v) == 162128 else 1,
        value_transform_reverse=lambda v: 162128 if int(v) == 0 else 0,
        reason="Circuit breaker replaced with sensor count param",
        requires_reboot=True,
        version="1.15",
    ),
    ParamChange(
        old_name="FW_ARSP_MODE",
        new_name="FW_USE_AIRSPD",
        change_type="value_transform",
        value_transform_forward=lambda v: 0 if int(v) == 1 else 1,
        value_transform_reverse=lambda v: 1 if int(v) == 0 else 0,
        reason="Airspeed mode simplified to enable/disable",
        version="1.15",
    ),
    ParamChange("COM_ARM_ARSP_EN", reason="Airspeed arming check removed in v1.15", version="1.15"),

    # ===================== Fixed-wing TECS =====================
    ParamChange("FW_T_I_GAIN_THR", "FW_T_THR_INTEG", "rename",
                reason="TECS params renamed in v1.15", version="1.15"),
    ParamChange("FW_T_THR_DAMP", "FW_T_THR_DAMPING", "rename",
                reason="TECS params renamed in v1.15", version="1.15"),
    ParamChange("FW_T_SPD_OMEGA", reason="TECS restructured in v1.15", version="1.15"),
    ParamChange("FW_T_TAS_R_TC", reason="TECS restructured in v1.15", version="1.15"),

    # ===================== Fixed-wing L1 → NPFG =====================
    ParamChange("FW_L1_PERIOD", "NPFG_PERIOD", "rename",
                reason="L1 guidance replaced by NPFG in v1.15", version="1.15"),
    ParamChange("FW_L1_DAMPING", "NPFG_DAMPING", "rename",
                reason="L1 guidance replaced by NPFG in v1.15", version="1.15"),
    ParamChange("FW_L1_R_SLEW_MAX", "NPFG_R_SLEW_MAX", "rename",
                reason="L1→NPFG transition in v1.15", version="1.15"),
    ParamChange("FW_USE_NPFG", reason="NPFG is now default, flag unnecessary", version="1.15"),

    # ===================== Fixed-wing misc =====================
    ParamChange("FW_CLMBOUT_DIFF", reason="Climbout logic changed in v1.15", version="1.15"),
    ParamChange("FW_LND_AIRSPD_SC", reason="Landing params restructured in v1.15", version="1.15"),
    ParamChange("FW_LND_HHDIST", reason="Landing logic changed in v1.15", version="1.15"),
    ParamChange("FW_LND_HVIRT", reason="Landing logic changed in v1.15", version="1.15"),
    ParamChange("FW_LND_TLALT", reason="Landing logic changed in v1.15", version="1.15"),
    ParamChange("FW_THR_ALT_SCL", reason="Throttle control changed in v1.15", version="1.15"),
    ParamChange("FW_THR_CRUISE", "FW_THR_TRIM", "rename",
                reason="Cruise throttle → trim throttle in v1.15", version="1.15"),
    ParamChange("FW_THR_LND_MAX", reason="Landing throttle logic changed in v1.15", version="1.15"),
    ParamChange("FW_DTRIM_P_FLPS", reason="Flap trim removed in v1.15", version="1.15"),
    ParamChange("FW_DTRIM_R_FLPS", reason="Flap trim removed in v1.15", version="1.15"),
    ParamChange("FW_FLAPERON_SCL", reason="Flaperon removed in v1.15", version="1.15"),
    ParamChange("FW_FLAPS_SCL", reason="Flap scale removed in v1.15", version="1.15"),
    ParamChange("FW_AT_START", reason="Autotuning changed in v1.15", version="1.15"),
    ParamChange("FW_AT_SYSID_AMP", reason="Autotuning changed in v1.15", version="1.15"),

    # ===================== Geofence =====================
    ParamChange("GF_ALTMODE", reason="Geofence restructured in v1.15", version="1.15"),

    # ===================== VTOL =====================
    ParamChange("VT_B_DEC_FF", reason="VTOL transition logic changed in v1.15", version="1.15"),
    ParamChange("VT_B_REV_DEL", reason="Back-transition changed in v1.15", version="1.15"),
    ParamChange("VT_B_REV_OUT", reason="Back-transition changed in v1.15", version="1.15"),
    ParamChange("VT_B_TRANS_THR", reason="Back-transition changed in v1.15", version="1.15"),
    ParamChange("VT_ARSP_TAU", reason="VTOL airspeed management changed in v1.15", version="1.15"),
    ParamChange("VT_FW_ALT_ERR", reason="VTOL altitude control changed in v1.15", version="1.15"),
    ParamChange("VT_FW_DIFTHR_SC", "VT_FW_DIFTHR_S_Y", "rename",
                reason="Differential throttle scale renamed in v1.15", version="1.15"),
    ParamChange("VT_FW_MOT_OFFID", reason="Motor off ID removed in v1.15", version="1.15"),
    ParamChange("VT_FW_PERM_STAB", reason="Permanent stabilization removed in v1.15", version="1.15"),
    ParamChange("VT_IDLE_PWM_MC", reason="MC idle PWM removed in v1.15", version="1.15"),
    ParamChange("VT_LND_PTCH_MIN", reason="Landing pitch min removed in v1.15", version="1.15"),
    ParamChange("VT_MC_ON_FMU", reason="FMU control changed in v1.15", version="1.15"),
    ParamChange("VT_MOT_ID", reason="Motor ID removed in v1.15", version="1.15"),
    ParamChange("VT_PSHER_RMP_DT", reason="Pusher ramp removed in v1.15", version="1.15"),
    ParamChange("VT_PTCH_MIN", reason="Pitch min removed in v1.15", version="1.15"),

    # ===================== RTL =====================
    ParamChange("RTL_DESCEND_MC", "RTL_DESCEND_ALT", "rename",
                reason="MC-specific descent → general descent altitude in v1.15", version="1.15"),
    ParamChange("RTL_HDG_MD", reason="RTL heading mode removed in v1.15", version="1.15"),

    # ===================== Landing detection =====================
    ParamChange("LNDMC_ALT_MAX", reason="MC landing detection changed in v1.15", version="1.15"),
    ParamChange("LNDMC_TRIG_TIME", reason="MC landing detection changed in v1.15", version="1.15"),
    ParamChange("LNDFW_AIRSPD_MAX", reason="FW landing detection changed in v1.15", version="1.15"),

    # ===================== Circuit breakers =====================
    ParamChange("CBRK_ENGINEFAIL", reason="Engine fail CB removed in v1.15", version="1.15"),
    ParamChange("CBRK_RATE_CTRL", reason="Rate control CB removed in v1.15", version="1.15"),
    ParamChange("CBRK_VELPOSERR", reason="Vel/pos error CB removed in v1.15", version="1.15"),

    # ===================== Commander =====================
    ParamChange("COM_BAT_ACT_T", reason="Battery action time removed in v1.15", version="1.15"),
    ParamChange("COM_EF_C2T", reason="Engine failure detection changed in v1.15", version="1.15"),
    ParamChange("COM_EF_THROT", reason="Engine failure detection changed in v1.15", version="1.15"),
    ParamChange("COM_EF_TIME", reason="Engine failure detection changed in v1.15", version="1.15"),
    ParamChange("COM_FLT_PROFILE", reason="Flight profile removed in v1.15", version="1.15"),
    ParamChange("COM_HLDL_REG_T", reason="Hold/loiter param removed in v1.15", version="1.15"),
    ParamChange("COM_KILL_DISARM", reason="Kill switch behavior changed in v1.15", version="1.15"),
    ParamChange("COM_MOT_TEST_EN", reason="Motor test param removed in v1.15", version="1.15"),
    ParamChange("COM_OBL_ACT", reason="Offboard loss action removed in v1.15", version="1.15"),
    ParamChange("COM_OBS_AVOID", reason="Obstacle avoidance param removed in v1.15", version="1.15"),
    ParamChange("COM_POSCTL_NAVL", reason="Posctl nav loiter removed in v1.15", version="1.15"),
    ParamChange("COM_POS_FS_EPV", reason="Position failsafe EPV removed in v1.15", version="1.15"),
    ParamChange("COM_PRED_BAT_FS", reason="Predictive battery FS removed in v1.15", version="1.15"),
    ParamChange("COM_RCL_ACT_T", reason="RC loss action time removed in v1.15", version="1.15"),
    ParamChange("COM_RC_ARM_HYST", reason="RC arm hysteresis removed in v1.15", version="1.15"),

    # ===================== Battery (general → numbered) =====================
    ParamChange("BAT_N_CELLS", "BAT1_N_CELLS", "rename",
                reason="General BAT_ → numbered BAT1_ in v1.15", version="1.15"),
    ParamChange("BAT_V_CHARGED", "BAT1_V_CHARGED", "rename",
                reason="General BAT_ → BAT1_ in v1.15", version="1.15"),
    ParamChange("BAT_V_EMPTY", "BAT1_V_EMPTY", "rename",
                reason="General BAT_ → BAT1_ in v1.15", version="1.15"),
    ParamChange("BAT_V_LOAD_DROP", "BAT1_V_LOAD_DROP", "rename",
                reason="General BAT_ → BAT1_ in v1.15", version="1.15"),

    # ===================== Airspeed =====================
    ParamChange("ASPD_FALLBACK_GW", reason="Airspeed fallback changed in v1.15", version="1.15"),
    ParamChange("ASPD_SC_P_NOISE", reason="Airspeed noise param removed in v1.15", version="1.15"),
    ParamChange("ASPD_W_P_NOISE", reason="Airspeed noise param removed in v1.15", version="1.15"),

    # ===================== Failure detection =====================
    ParamChange("FD_ESCS_EN", reason="ESC failure detection changed in v1.15", version="1.15"),
    ParamChange("FD_MIN_DIST_TRM", reason="Failure detection changed in v1.15", version="1.15"),
    ParamChange("FD_MPC_VZ_THR", reason="Failure detection changed in v1.15", version="1.15"),
    ParamChange("FD_MPC_VZ_TTRI", reason="Failure detection changed in v1.15", version="1.15"),

    # ===================== Runway takeoff =====================
    ParamChange("RWTO_AIRSPD_SCL", reason="Runway takeoff changed in v1.15", version="1.15"),
    ParamChange("RWTO_HDG", reason="Runway heading removed in v1.15", version="1.15"),
    ParamChange("RWTO_MAX_PITCH", "RWTO_PITCH", "rename",
                reason="Max pitch → pitch simplified in v1.15", version="1.15"),
    ParamChange("RWTO_MAX_ROLL", reason="Runway roll limit removed in v1.15", version="1.15"),
    ParamChange("RWTO_NAV_ALT", reason="Runway nav altitude removed in v1.15", version="1.15"),

    # ===================== Sensors =====================
    ParamChange("SENS_FLOW_MAXHGT", reason="Optical flow params changed in v1.15", version="1.15"),
    ParamChange("SENS_FLOW_MAXR", reason="Optical flow params changed in v1.15", version="1.15"),
    ParamChange("SENS_FLOW_MINHGT", reason="Optical flow params changed in v1.15", version="1.15"),
    ParamChange("SENS_FLOW_ROT", reason="Optical flow params changed in v1.15", version="1.15"),

    # ===================== Misc =====================
    ParamChange("GND_SPEED_THR_SC", reason="Ground speed throttle removed in v1.15", version="1.15"),
    ParamChange("LAUN_ALL_ON", reason="Launch params changed in v1.15", version="1.15"),
    ParamChange("LAUN_CAT_A", reason="Launch params changed in v1.15", version="1.15"),
    ParamChange("LAUN_CAT_MDEL", reason="Launch params changed in v1.15", version="1.15"),
    ParamChange("LAUN_CAT_PMAX", reason="Launch params changed in v1.15", version="1.15"),
    ParamChange("LAUN_CAT_T", reason="Launch params changed in v1.15", version="1.15"),
    ParamChange("MAV_ODOM_LP", reason="Odometry LP removed in v1.15", version="1.15"),
    ParamChange("MC_AT_START", reason="MC autotuning changed in v1.15", version="1.15"),
    ParamChange("MIS_DIST_1WP", reason="Mission distance check removed in v1.15", version="1.15"),
    ParamChange("MIS_DIST_WPS", reason="Mission distance check removed in v1.15", version="1.15"),
    ParamChange("MIS_LTRMIN_ALT", reason="Mission loiter alt removed in v1.15", version="1.15"),
    ParamChange("MIS_TAKEOFF_REQ", reason="Takeoff requirement removed in v1.15", version="1.15"),
    ParamChange("MIS_WP_BLW_HOME", reason="WP below home removed in v1.15", version="1.15"),
    ParamChange("MOT_ORDERING", reason="Motor ordering removed in v1.15", version="1.15"),
    ParamChange("MOT_SLEW_MAX", reason="Motor slew rate removed in v1.15", version="1.15"),
    ParamChange("MPC_HOLD_DZ", reason="Hold deadzone removed in v1.15", version="1.15"),
    ParamChange("MPC_ORB_RAD_MAX", reason="Orbit params changed in v1.15", version="1.15"),
    ParamChange("MPC_ORB_VEL", reason="Orbit params changed in v1.15", version="1.15"),
    ParamChange("MPC_SPOOLUP_TIME", reason="Spoolup removed in v1.15", version="1.15"),
    ParamChange("MPC_USE_HTE", reason="Hover thrust estimator changed in v1.15", version="1.15"),
    ParamChange("MPC_XY_MAN_EXPO", reason="XY manual expo removed in v1.15", version="1.15"),
    ParamChange("MPC_XY_VEL_LP", reason="Velocity LP removed in v1.15", version="1.15"),
    ParamChange("MPC_YAW_EXPO", reason="Yaw expo removed in v1.15", version="1.15"),
    ParamChange("MPC_Z_MAN_EXPO", reason="Z manual expo removed in v1.15", version="1.15"),
    ParamChange("MPC_Z_VEL_LP", reason="Velocity LP removed in v1.15", version="1.15"),
    ParamChange("NAV_FT_DST", reason="Follow target removed in v1.15", version="1.15"),
    ParamChange("NAV_FT_FS", reason="Follow target removed in v1.15", version="1.15"),
    ParamChange("NAV_FT_RS", reason="Follow target removed in v1.15", version="1.15"),
    ParamChange("NAV_MIN_FT_HT", reason="Follow target removed in v1.15", version="1.15"),
    ParamChange("NAV_TRAFF_A_RADM", reason="Traffic params removed in v1.15", version="1.15"),
    ParamChange("NAV_TRAFF_A_RADU", reason="Traffic params removed in v1.15", version="1.15"),
    ParamChange("NAV_TRAFF_IGNADR", reason="Traffic params removed in v1.15", version="1.15"),
    ParamChange("NAV_TRAFF_IGNCNT", reason="Traffic params removed in v1.15", version="1.15"),
    ParamChange("NPFG_EN_MIN_GSP", reason="NPFG min ground speed removed in v1.15", version="1.15"),
    ParamChange("NPFG_GSP_MAX_TK", reason="NPFG ground speed max removed in v1.15", version="1.15"),
    ParamChange("NPFG_TRACK_KEEP", reason="NPFG track keep removed in v1.15", version="1.15"),
    ParamChange("NPFG_WIND_REG", reason="NPFG wind reg removed in v1.15", version="1.15"),

    # ===================== RC deadzone & mapping =====================
    *[ParamChange(f"RC{i}_DZ", reason=f"RC{i} deadzone removed in v1.15", version="1.15")
      for i in range(1, 19)],
    ParamChange("RC_MAP_ACRO_SW", reason="RC mode switch removed in v1.15", version="1.15"),
    ParamChange("RC_MAP_MAN_SW", reason="RC mode switch removed in v1.15", version="1.15"),
    ParamChange("RC_MAP_POSCTL_SW", reason="RC mode switch removed in v1.15", version="1.15"),
    ParamChange("RC_MAP_RATT_SW", reason="RC mode switch removed in v1.15", version="1.15"),
    ParamChange("RC_MAP_STAB_SW", reason="RC mode switch removed in v1.15", version="1.15"),
]

# ---------------------------------------------------------------------------
# v1.15 → v1.16
# ---------------------------------------------------------------------------
TRANSITION_1_15_TO_1_16: list[ParamChange] = [
    ParamChange("BAT1_V_LOAD_DROP",
                reason="Thrust-based load compensation removed in v1.16; use BAT1_R_INTERNAL",
                version="1.16"),
    ParamChange("COM_POS_FS_DELAY",
                reason="Position loss failsafe delay hardcoded to 1s in v1.16",
                version="1.16"),
    ParamChange("MIS_PD_TO", "MIS_COMMAND_TOUT", "rename",
                reason="Delivery timeout → generic mission command timeout in v1.16",
                version="1.16"),
]

# ---------------------------------------------------------------------------
# v1.16 → v1.17
# ---------------------------------------------------------------------------
TRANSITION_1_16_TO_1_17: list[ParamChange] = [
    ParamChange("MPC_HOLD_DZ", "MAN_DEADZONE", "rename",
                reason="MC-specific deadzone → global deadzone in v1.17",
                version="1.17"),
    ParamChange("MPC_XY_MAN_EXPO",
                reason="XY manual expo removed in v1.17", version="1.17"),
    ParamChange("MPC_YAW_EXPO",
                reason="Yaw expo removed in v1.17", version="1.17"),
    ParamChange("MPC_Z_MAN_EXPO",
                reason="Z manual expo removed in v1.17", version="1.17"),
]

# ---------------------------------------------------------------------------
# Master transition registry
# ---------------------------------------------------------------------------
TRANSITIONS: dict[tuple[str, str], list[ParamChange]] = {
    ("1.13", "1.14"): TRANSITION_1_13_TO_1_14,
    ("1.14", "1.15"): TRANSITION_1_14_TO_1_15,
    ("1.15", "1.16"): TRANSITION_1_15_TO_1_16,
    ("1.16", "1.17"): TRANSITION_1_16_TO_1_17,
}


# ===========================================================================
# Automatic version detection
# ===========================================================================

def detect_version(params: dict[str, Any]) -> str:
    """Detect PX4 version from a parameter set (autopilot or reference).

    Uses presence/absence of version-specific parameters as fingerprints.
    """
    param_names = set(params.keys()) if isinstance(params, dict) else set(params)

    # v1.13: has EKF2_AID_MASK (removed in v1.14)
    if "EKF2_AID_MASK" in param_names:
        return "1.13"

    # v1.14: has EKF2_GPS_CTRL but still has SYS_MC_EST_GROUP (removed in v1.15)
    if "SYS_MC_EST_GROUP" in param_names:
        return "1.14"

    # v1.15 vs v1.16: BAT1_V_LOAD_DROP exists in v1.15, removed in v1.16
    if "BAT1_V_LOAD_DROP" in param_names:
        return "1.15"

    # v1.16 vs v1.17: MPC_XY_MAN_EXPO exists in v1.16, removed in v1.17
    if "MPC_XY_MAN_EXPO" in param_names:
        return "1.16"

    return "1.17"


# ===========================================================================
# VersionMapper — Bi-directional parameter translation
# ===========================================================================

class VersionMapper:
    """Translates parameters between any two supported PX4 versions.

    Builds a chain of transitions and applies them sequentially.
    Forward: source < target (e.g., 1.13 → 1.17)
    Reverse: source > target (e.g., 1.17 → 1.13)
    """

    def __init__(self, source_version: str, target_version: str,
                 autopilot_params: dict[str, tuple]):
        self.source_version = source_version
        self.target_version = target_version
        self.ap_params = autopilot_params
        self.direction = "forward"  # or "reverse"
        self.chain: list[tuple[str, list[ParamChange]]] = []
        self.stats = {
            "mapped": 0, "removed": 0, "split": 0,
            "passthrough": 0, "reverse_mapped": 0,
        }
        self.mapping_log: list[dict] = []

        self._build_chain()

    def _build_chain(self):
        """Build the ordered list of transitions from source to target."""
        src_idx = SUPPORTED_VERSIONS.index(self.source_version) \
            if self.source_version in SUPPORTED_VERSIONS else len(SUPPORTED_VERSIONS) - 1
        tgt_idx = SUPPORTED_VERSIONS.index(self.target_version) \
            if self.target_version in SUPPORTED_VERSIONS else len(SUPPORTED_VERSIONS) - 1

        if src_idx < tgt_idx:
            self.direction = "forward"
            for i in range(src_idx, tgt_idx):
                key = (SUPPORTED_VERSIONS[i], SUPPORTED_VERSIONS[i + 1])
                if key in TRANSITIONS:
                    self.chain.append((f"{key[0]}→{key[1]}", TRANSITIONS[key]))
        elif src_idx > tgt_idx:
            self.direction = "reverse"
            for i in range(src_idx - 1, tgt_idx - 1, -1):
                key = (SUPPORTED_VERSIONS[i], SUPPORTED_VERSIONS[i + 1])
                if key in TRANSITIONS:
                    self.chain.append((f"{key[1]}→{key[0]}", TRANSITIONS[key]))
        # else: same version, no chain needed

    def translate(self, ref_params: dict[str, tuple]) -> dict[str, tuple]:
        """Translate parameters from source_version to target_version.

        Returns a new dict with translated parameter names/values.
        Only includes parameters that exist on the target autopilot.
        """
        self.stats = {
            "mapped": 0, "removed": 0, "split": 0,
            "passthrough": 0, "reverse_mapped": 0,
        }
        self.mapping_log = []

        result = dict(ref_params)

        for transition_label, changes in self.chain:
            if self.direction == "forward":
                result = self._apply_forward(result, changes, transition_label)
            else:
                result = self._apply_reverse(result, changes, transition_label)

        # Final validation: only keep params that exist on autopilot
        validated = {}
        for name, val_tuple in result.items():
            if name in self.ap_params:
                validated[name] = val_tuple
            else:
                self.stats["passthrough"] += 1  # unknown param, not on AP

        return validated

    def _apply_forward(self, params: dict, changes: list[ParamChange],
                       label: str) -> dict:
        """Apply a single version transition in forward direction."""
        # Build lookup of old_name → change
        change_map = {c.old_name: c for c in changes}
        result = {}

        for name, val_tuple in params.items():
            if name not in change_map:
                result[name] = val_tuple
                continue

            change = change_map[name]
            value, ptype = val_tuple

            if change.change_type == "removed":
                self.stats["removed"] += 1
                self.mapping_log.append({
                    "old": name, "new": None, "action": "removed",
                    "old_val": value, "new_val": None,
                    "version": change.version, "reason": change.reason,
                })

            elif change.change_type == "rename":
                new_name = change.new_name
                result[new_name] = val_tuple
                self.stats["mapped"] += 1
                self.mapping_log.append({
                    "old": name, "new": new_name, "action": "rename",
                    "old_val": value, "new_val": value,
                    "version": change.version, "reason": change.reason,
                })

            elif change.change_type == "value_transform":
                new_name = change.new_name or name
                new_val = change.value_transform_forward(value) \
                    if change.value_transform_forward else value
                result[new_name] = (new_val, ptype)
                self.stats["mapped"] += 1
                self.mapping_log.append({
                    "old": name, "new": new_name, "action": "value_transform",
                    "old_val": value, "new_val": new_val,
                    "version": change.version, "reason": change.reason,
                })

            elif change.change_type == "split":
                if change.split_targets:
                    for target in change.split_targets:
                        new_val = target["extract_forward"](value)
                        new_type = target.get("type", MAV_PARAM_TYPE_INT32)
                        result[target["name"]] = (new_val, new_type)
                        self.mapping_log.append({
                            "old": name, "new": target["name"],
                            "action": "split",
                            "old_val": value, "new_val": new_val,
                            "version": change.version, "reason": change.reason,
                        })
                    self.stats["split"] += 1

        return result

    def _apply_reverse(self, params: dict, changes: list[ParamChange],
                       label: str) -> dict:
        """Apply a single version transition in reverse direction."""
        # For reverse: new_name → old_name
        result = dict(params)

        for change in changes:
            if change.change_type == "removed":
                # Cannot reverse a removal — skip
                continue

            elif change.change_type == "rename":
                if change.new_name and change.new_name in result:
                    val_tuple = result.pop(change.new_name)
                    result[change.old_name] = val_tuple
                    self.stats["reverse_mapped"] += 1
                    self.mapping_log.append({
                        "old": change.new_name, "new": change.old_name,
                        "action": "reverse_rename",
                        "old_val": val_tuple[0], "new_val": val_tuple[0],
                        "version": change.version, "reason": change.reason,
                    })

            elif change.change_type == "value_transform":
                new_name = change.new_name or change.old_name
                if new_name in result:
                    value, ptype = result.pop(new_name)
                    rev_val = change.value_transform_reverse(value) \
                        if change.value_transform_reverse else value
                    result[change.old_name] = (rev_val, ptype)
                    self.stats["reverse_mapped"] += 1
                    self.mapping_log.append({
                        "old": new_name, "new": change.old_name,
                        "action": "reverse_transform",
                        "old_val": value, "new_val": rev_val,
                        "version": change.version, "reason": change.reason,
                    })

            elif change.change_type == "split":
                # Reverse split: merge multiple targets back into one bitmask
                if change.split_targets:
                    merged_val = 0
                    all_present = True
                    for target in change.split_targets:
                        if target["name"] in result:
                            target_val = result[target["name"]][0]
                            merged_val |= target["inject_reverse"](target_val)
                        else:
                            all_present = False

                    if all_present:
                        for target in change.split_targets:
                            result.pop(target["name"], None)
                        result[change.old_name] = (merged_val, MAV_PARAM_TYPE_INT32)
                        self.stats["reverse_mapped"] += 1
                        self.mapping_log.append({
                            "old": "split_merge", "new": change.old_name,
                            "action": "reverse_split",
                            "old_val": "multiple", "new_val": merged_val,
                            "version": change.version, "reason": change.reason,
                        })

        return result

    def get_mapping_report(self) -> list[dict]:
        """Return mapping log for dashboard display."""
        return self.mapping_log

    def get_version_chain_display(self) -> str:
        """Return a human-readable version chain string."""
        if not self.chain:
            return f"v{self.source_version} (same version)"
        labels = [label for label, _ in self.chain]
        return f"v{self.source_version} → " + " → ".join(
            f"v{l.split('→')[1]}" for l in labels
        )


# ===========================================================================
# RuntimeProfileAdapter — normalize reference params to the active SITL profile
# ===========================================================================

class RuntimeProfileAdapter:
    """Adapts reference params so they match the active SITL runtime profile.

    The reference file is authored for the legacy Gazebo Classic VTOL airframe
    (`SYS_AUTOSTART=1040`). Our supported runtime profiles use different
    autostart IDs, so we normalize the parameter before diff/sync.
    """

    PROFILE_AUTOSTARTS: dict[str, int] = {
        "gz_standard_vtol": 4004,
        "sih_standard_vtol": 10043,
    }

    def __init__(self, profile: str):
        self.profile = profile
        self.stats = {"runtime_profile": 0}
        self.mapping_log: list[dict] = []

    def adapt(self, params: dict[str, tuple]) -> dict[str, tuple]:
        """Return params normalized for the configured runtime profile."""
        self.stats = {"runtime_profile": 0}
        self.mapping_log = []

        if self.profile not in self.PROFILE_AUTOSTARTS:
            return dict(params)

        result = dict(params)
        target_autostart = self.PROFILE_AUTOSTARTS[self.profile]
        current = result.get("SYS_AUTOSTART")

        if current is None:
            return result

        current_value, current_type = current
        current_value = int(current_value)

        if current_value == 1040 and current_value != target_autostart:
            result["SYS_AUTOSTART"] = (target_autostart, current_type)
            self.stats["runtime_profile"] += 1
            self.mapping_log.append({
                "old": "SYS_AUTOSTART",
                "new": "SYS_AUTOSTART",
                "action": "runtime_profile",
                "old_val": current_value,
                "new_val": target_autostart,
                "version": self.profile,
                "reason": "Normalized legacy VTOL reference airframe to active SITL profile",
            })

        return result

    def get_mapping_report(self) -> list[dict]:
        """Return runtime profile adaptation log for dashboard display."""
        return self.mapping_log


# ===========================================================================
# SafetyChecker — Parameter safety validation
# ===========================================================================

class SafetyChecker:
    """Validates parameter values against safety constraints.

    Categories:
      - BLOCKED: Never allow remote override
      - RANGE_CHECKS: Only allow within min/max bounds
      - WARN_ONLY: Allow but log warning
    """

    BLOCKED: dict[str, str] = {
        "CBRK_FLIGHTTERM": "Flight termination circuit breaker must not be overridden remotely",
        "CBRK_SUPPLY_CHK": "Power supply check circuit breaker must not be overridden remotely",
        "CBRK_IO_SAFETY": "IO safety switch circuit breaker must not be overridden remotely",
        "CBRK_USB_CHK": "USB check circuit breaker must not be overridden remotely",
    }

    LOCAL_OWNED_EXACT: dict[str, str] = {
        "SYS_AUTOSTART": "Airframe identity is local-owned and cannot be overridden by the server",
        "SYS_AUTOCONFIG": "Autoconfiguration is local-owned and cannot be overridden by the server",
        "SYS_MC_EST_GROUP": "Estimator selection is local-owned and cannot be overridden by the server",
        "NAV_FORCE_VT": "VTOL force mode is local-owned and cannot be overridden by the server",
        "MIS_TAKEOFF_ALT": "Takeoff altitude is local-owned and cannot be overridden by the server",
    }

    LOCAL_OWNED_PREFIXES: dict[str, str] = {
        "SYS_": "System identity and board-level configuration are local-owned",
        "VT_": "VTOL airframe tuning is local-owned",
        "FW_": "Fixed-wing tuning is local-owned",
        "MC_": "Multicopter controller tuning is local-owned",
        "MPC_": "Multicopter position controller tuning is local-owned",
        "EKF2_": "Estimator configuration is local-owned",
        "CAL_": "Sensor calibration is local-owned",
        "CBRK_": "Circuit breaker settings are local-owned",
        "SENS_": "Sensor hardware configuration is local-owned",
        "ASPD_": "Airspeed hardware configuration is local-owned",
        "BAT": "Battery hardware configuration is local-owned",
        "RC_": "RC configuration is local-owned",
        "LNDMC_": "Multicopter landing tuning is local-owned",
        "LNDFW_": "Fixed-wing landing tuning is local-owned",
        "COM_ARM_": "Arming policy configuration is local-owned",
    }

    SERVER_ALLOWLIST: set[str] = {
        "RTL_RETURN_ALT",
        "RTL_DESCEND_ALT",
        "RTL_LAND_DELAY",
        "RTL_CONE_ANG",
        "RTL_DESCEND_MC",
        "RTL_HDG_MD",
        "RTL_LOITER_RAD",
        "RTL_MIN_DIST",
        "RTL_PLD_MD",
        "RTL_TIME_FACTOR",
        "RTL_TIME_MARGIN",
        "RTL_TYPE",
        "NAV_ACC_RAD",
        "NAV_DLL_ACT",
        "NAV_RCL_ACT",
        "NAV_LOITER_RAD",
        "GF_ACTION",
        "GF_ALTMODE",
        "GF_MAX_HOR_DIST",
        "GF_MAX_VER_DIST",
        "GF_PREDICT",
        "GF_SOURCE",
        "COM_DISARM_LAND",
        "COM_LOW_BAT_ACT",
        "MIS_DIST_1WP",
        "MIS_DIST_WPS",
        "MIS_LTRMIN_ALT",
        "MIS_MNT_YAW_CTL",
        "MIS_WP_BLW_HOME",
        "MIS_YAW_ERR",
        "MIS_YAW_TMT",
    }

    SITL_BLOCKED_EXACT: dict[str, str] = {
        "SYS_HAS_NUM_ASPD": "Hardware airspeed sensor presence must be managed locally in SITL",
        "EKF2_OF_CTRL": "Optical flow source selection is simulator-local in SITL",
        "EKF2_HGT_REF": "Primary height reference must stay on the simulator defaults in SITL",
        "BAT1_SOURCE": "Battery source configuration is simulator-local in SITL",
        "BAT2_SOURCE": "Battery source configuration is simulator-local in SITL",
    }

    SITL_BLOCKED_PREFIXES: dict[str, str] = {
        "CAL_": "Sensor calibration parameters must stay on the simulator defaults in SITL",
        "ASPD_": "Airspeed hardware parameters must stay on the simulator defaults in SITL",
        "BAT_": "Battery hardware parameters must stay on the simulator defaults in SITL",
        "BAT1_": "Battery hardware parameters must stay on the simulator defaults in SITL",
        "BAT2_": "Battery hardware parameters must stay on the simulator defaults in SITL",
        "SENS_BOARD_": "Board sensor offsets must stay on the simulator defaults in SITL",
        "SENS_DPRES_": "Differential pressure calibration must stay on the simulator defaults in SITL",
        "RC_MAP_": "RC mapping should not be overwritten from the remote reference in SITL",
    }

    # (min, max, description) — warn-only, does not block
    RANGE_CHECKS: dict[str, tuple[float, float, str]] = {
        "MC_ROLLRATE_P": (0.01, 0.5, "Roll rate P gain"),
        "MC_PITCHRATE_P": (0.01, 0.5, "Pitch rate P gain"),
        "MC_YAWRATE_P": (0.01, 0.5, "Yaw rate P gain"),
        "MPC_Z_VEL_MAX_UP": (0.5, 8.0, "Max vertical speed up (m/s)"),
        "MPC_Z_VEL_MAX_DN": (0.5, 8.0, "Max vertical speed down (m/s)"),
        "MPC_XY_VEL_MAX": (1.0, 20.0, "Max horizontal speed (m/s)"),
        "MPC_THR_MAX": (0.5, 1.0, "Max throttle"),
        "MPC_THR_MIN": (0.0, 0.3, "Min throttle"),
        "MPC_THR_HOVER": (0.1, 0.8, "Hover throttle"),
        "GF_ACTION": (0, 4, "Geofence action"),
        "MPC_TILTMAX_AIR": (10.0, 60.0, "Max tilt in air (deg)"),
        "MPC_MAN_TILT_MAX": (10.0, 60.0, "Max manual tilt (deg)"),
    }

    WARN_ONLY: set[str] = {
        "COM_ARM_WO_GPS",
        "COM_ARM_AUTH_REQ",
        "COM_DISARM_LAND",
        "NAV_RCL_ACT",
        "NAV_DLL_ACT",
        "COM_LOW_BAT_ACT",
    }

    def __init__(self, sim_profile: str | None = None):
        self.sim_profile = sim_profile or ""

    @classmethod
    def local_owned_params(cls) -> list[str]:
        return sorted(list(cls.LOCAL_OWNED_PREFIXES.keys()) + list(cls.LOCAL_OWNED_EXACT.keys()))

    @classmethod
    def server_sync_policy(cls) -> str:
        return "allowlist-first"

    def _check_local_owned(self, name: str) -> tuple[str, str] | None:
        if name in self.LOCAL_OWNED_EXACT:
            return "block", self.LOCAL_OWNED_EXACT[name]

        for prefix, reason in self.LOCAL_OWNED_PREFIXES.items():
            if name.startswith(prefix):
                return "block", reason

        return None

    def _check_sitl_blockers(self, name: str) -> tuple[str, str] | None:
        if not self.sim_profile:
            return None

        if name in self.SITL_BLOCKED_EXACT:
            return "block", self.SITL_BLOCKED_EXACT[name]

        for prefix, reason in self.SITL_BLOCKED_PREFIXES.items():
            if name.startswith(prefix):
                return "block", reason

        if name.startswith("RC") and name.endswith("_REV"):
            return "block", "RC channel reversal must stay on the simulator defaults in SITL"

        return None

    def check(self, name: str, value: Any, param_type: int) -> tuple[str, str]:
        """Check if a parameter value is safe to apply.

        Returns: (action, reason)
          action: 'allow' | 'block' | 'warn'
          reason: human-readable explanation (empty for 'allow')
        """
        if name in self.BLOCKED:
            return "block", self.BLOCKED[name]

        sitl_override = self._check_sitl_blockers(name)
        if sitl_override:
            return sitl_override

        if name in self.RANGE_CHECKS:
            min_val, max_val, desc = self.RANGE_CHECKS[name]
            num_val = float(value)
            if num_val < min_val or num_val > max_val:
                return "block", (
                    f"{desc}: value {num_val} outside safe range "
                    f"[{min_val}, {max_val}]"
                )

        if name in self.WARN_ONLY:
            return "warn", f"Safety-sensitive parameter {name} being modified"

        return "allow", ""

    def check_server_param(self, name: str, value: Any, param_type: int) -> tuple[str, str]:
        """Check a server-owned parameter against the ground-sync policy."""
        local_owned = self._check_local_owned(name)
        if local_owned:
            return local_owned

        action, reason = self.check(name, value, param_type)
        if action == "block":
            return action, reason

        if name not in self.SERVER_ALLOWLIST:
            return "block", "Server sync allowlist does not permit this parameter"

        return action, reason

    def filter_params(
        self,
        params: dict[str, tuple],
        server_sync: bool = True,
    ) -> tuple[dict[str, tuple], list[dict]]:
        """Filter a full parameter dict through safety checks."""
        safe_params: dict[str, tuple] = {}
        violations: list[dict] = []

        for name, (value, ptype) in params.items():
            action, reason = self.check_server_param(name, value, ptype) if server_sync else self.check(name, value, ptype)
            if action == "block":
                violations.append({
                    "name": name,
                    "action": "filtered",
                    "value": value,
                    "reason": reason,
                })
                log.warning("SAFETY FILTER: %s = %s — %s", name, value, reason)
                continue

            safe_params[name] = (value, ptype)
            if action == "warn":
                violations.append({
                    "name": name,
                    "action": "warned",
                    "value": value,
                    "reason": reason,
                })
                log.warning("SAFETY WARN: %s = %s — %s", name, value, reason)

        return safe_params, violations

    def filter_diff(self, diff: list[tuple[str, Any, int]], server_sync: bool = True
                    ) -> tuple[list[tuple[str, Any, int]], list[dict]]:
        """Filter a diff list through safety checks.

        Returns: (safe_diff, violations)
        """
        safe_diff = []
        violations = []

        for name, value, ptype in diff:
            action, reason = self.check_server_param(name, value, ptype) if server_sync else self.check(name, value, ptype)
            if action == "block":
                violations.append({
                    "name": name, "action": "filtered",
                    "value": value, "reason": reason,
                })
                log.warning("SAFETY FILTER: %s = %s — %s", name, value, reason)
            elif action == "warn":
                violations.append({
                    "name": name, "action": "warned",
                    "value": value, "reason": reason,
                })
                log.warning("SAFETY WARN: %s = %s — %s", name, value, reason)
                safe_diff.append((name, value, ptype))
            else:
                safe_diff.append((name, value, ptype))

        return safe_diff, violations


# ===========================================================================
# RebootDetector — Detect parameters that require reboot
# ===========================================================================

class RebootDetector:
    """Tracks whether any changed parameters require a system reboot."""

    REBOOT_PARAMS: set[str] = {
        # EKF2 control params
        "EKF2_GPS_CTRL", "EKF2_EV_CTRL", "EKF2_OF_CTRL", "EKF2_HGT_REF",
        "EKF2_EN", "EKF2_IMU_CTRL", "EKF2_RNG_CTRL", "EKF2_DRAG_CTRL",
        # System
        "SYS_AUTOSTART", "SYS_AUTOCONFIG", "SYS_HAS_NUM_ASPD",
        "SYS_MC_EST_GROUP",
        # MAVLink
        "MAV_0_CONFIG", "MAV_1_CONFIG", "MAV_2_CONFIG",
        "MAV_0_RATE", "MAV_1_RATE", "MAV_2_RATE",
        # Estimator enables
        "ATT_EN", "LPE_EN",
        # Battery
        "BAT1_SOURCE", "BAT2_SOURCE",
    }

    REBOOT_PREFIXES: list[str] = [
        "SENS_EN_",
        "UAVCAN_",
        "CANNODE_",
        "SER_",      # Serial port configs
    ]

    def __init__(self):
        self.triggered_params: list[str] = []
        self.reboot_needed: bool = False

    def check(self, param_name: str) -> bool:
        """Check if a parameter requires reboot. Records it if so."""
        needs_reboot = False

        if param_name in self.REBOOT_PARAMS:
            needs_reboot = True
        else:
            for prefix in self.REBOOT_PREFIXES:
                if param_name.startswith(prefix):
                    needs_reboot = True
                    break

        if needs_reboot:
            if param_name not in self.triggered_params:
                self.triggered_params.append(param_name)
            self.reboot_needed = True

        return needs_reboot

    def reset(self):
        """Clear reboot state (after reboot or acknowledgment)."""
        self.triggered_params = []
        self.reboot_needed = False

    def get_summary(self) -> str:
        """Human-readable summary for logging/display."""
        if not self.reboot_needed:
            return ""
        return f"REBOOT REQUIRED — {len(self.triggered_params)} param(s): " + \
               ", ".join(self.triggered_params)
