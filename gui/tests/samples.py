"""Illustrative main.cpp-shaped snapshots, not measured hardware data."""
T211 = {
    "T": 211, "state": "ARMED", "motion_state": "IDLE", "operation": "HOME",
    "operation_status": "COMPLETED", "home_id13_last_verified": "ON",
    "home_phase": "COMPLETED", "home_phase_code": 11, "feedback_valid": True,
    "torque_write_enabled": True, "pwm_output_enabled": False,
    "position_output_enabled": True, "physical_servo_enabled": True,
    "torque_off_verified": False, "initialization_complete": False,
    "calibration_valid": False, "move_allowed": False,
    "vendor_park_enabled": True, "control_mode": "POSITION",
}
T221 = {"T": 221, "ok": True, "servo_ids": [11, 12, 13, 14, 15, 16, 17],
        "positions": [2043, 1703, 2386, 2927, 1549, 2048, 2046],
        "velocities": [0, -2, 1, 0, 0, 0, 0], "oldest_age_us": 12500}
OTHERS = [
    {"T": 219, "initialization_status": "NOT_INITIALIZED", "initialization_complete": False,
     "calibration_valid": False, "move_allowed": False, "execution_enabled": False},
    {"T": 220, "schema_version": 1, "calibration_valid": False, "record_verified": False,
     "persisted": False, "zero_raw": [None]*7, "direction": [None]*7,
     "raw_limits": [None]*7, "shoulder_pair_sum_raw": None},
    {"T": 222, "development_mode": True, "joint_limits_verified": False,
     "fault_hold_output_enabled": False, "fault_hold_bench_enabled": True,
     "home_execution_enabled": True, "full_home_execution_enabled": True,
     "home_safe_fault_hold_enabled": False, "fault_recorded": False,
     "feedback_fresh_at_fault": False, "id13_last_verified_off_at_fault": False,
     "fault_home_phase_code": 0, "fault_id13_last_verified_code": 0},
    {"T": 229, "state": "HOMING", "operation": "HOME", "operation_status": "RUNNING",
     "home_phase_code": 10, "home_stage": 2, "home_target_valid": True,
     "home_targets": [2043, 1703, 0, 2927, 1549, 2048, 2046], "fault_hold_status": "IDLE"},
    {"T": 230, "scan_verified": True, "torque_on_mask": 4, "mode_mismatch_mask": 0,
     "servo_ids": [11, 12, 13, 14, 15, 16, 17], "torque_state_current": False},
]
