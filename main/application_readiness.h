#pragma once
// Motor FSM remains independent. No hardware output or persisted HOME history.
namespace application_readiness {
struct Inputs { bool initialized, calibrated, armed, full_home, feedback, unknown, pending; };
inline const char* Reason(const Inputs& i) {
    if (!i.initialized) return "INITIALIZATION_REQUIRED";
    if (!i.calibrated) return "CALIBRATION_REQUIRED";
    if (!i.armed) return "NOT_ARMED";
    if (i.unknown) return "MOVE_UNKNOWN";
    if (i.pending) return "CONTROL_PENDING";
    if (!i.full_home) return "HOME_REQUIRED";
    if (!i.feedback) return "FEEDBACK_UNSAFE";
    return "READY";
}
inline bool Ready(const Inputs& i) { return i.initialized && i.calibrated && i.armed && i.full_home && i.feedback && !i.unknown && !i.pending; }
}
