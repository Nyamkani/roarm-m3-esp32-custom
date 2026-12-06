#pragma once
// Development-only use of fixed manufacturer JointMapper coordinates.
// Does NOT verify calibration, write NVS, or enable physical MOVE/STOP outputs.
#ifndef MOTOR_CALIBRATION_TEST_BYPASS
#define MOTOR_CALIBRATION_TEST_BYPASS 1
#endif
#if MOTOR_CALIBRATION_TEST_BYPASS != 0 && MOTOR_CALIBRATION_TEST_BYPASS != 1
#error "MOTOR_CALIBRATION_TEST_BYPASS must be 0 or 1"
#endif
// Motor FSM remains independent. No hardware output or persisted HOME history.
namespace application_readiness {
inline constexpr bool CalibrationBypassActive() { return MOTOR_CALIBRATION_TEST_BYPASS == 1; }
inline constexpr bool CalibrationPermitted(bool valid) { return valid || CalibrationBypassActive(); }
struct Inputs { bool initialized, calibrated, armed, full_home, feedback, unknown, pending; };
inline const char* Reason(const Inputs& i) {
    if (!i.initialized) return "INITIALIZATION_REQUIRED";
    if (!CalibrationPermitted(i.calibrated)) return "CALIBRATION_REQUIRED";
    if (!i.armed) return "NOT_ARMED";
    if (i.unknown) return "MOVE_UNKNOWN";
    if (i.pending) return "CONTROL_PENDING";
    if (!i.full_home) return "HOME_REQUIRED";
    if (!i.feedback) return "FEEDBACK_UNSAFE";
    return "READY";
}
inline bool Ready(const Inputs& i) { return i.initialized && CalibrationPermitted(i.calibrated) && i.armed && i.full_home && i.feedback && !i.unknown && !i.pending; }
}
