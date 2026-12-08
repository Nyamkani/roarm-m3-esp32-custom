#include "arm_command_interface.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include "cJSON.h"
#include "esp_timer.h"

namespace {

constexpr std::size_t kMaxJsonBytes = 512;

// Require explicit numeric fields. cJSON allows booleans, strings and nulls;
// these are rejected rather than silently interpreted as zero.
bool ReadFinite(const cJSON* root, const char* key, double& result) {
    const cJSON* field = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsNumber(field) || !std::isfinite(field->valuedouble)) {
        return false;
    }
    result = field->valuedouble;
    return true;
}

bool ReadFloat(const cJSON* root, const char* key, float& result) {
    double number = 0.0;
    if (!ReadFinite(root, key, number) ||
        std::abs(number) > std::numeric_limits<float>::max()) {
        return false;
    }
    result = static_cast<float>(number);
    return std::isfinite(result);
}

// The v0.16 execution layer has no trajectory speed/acceleration control.
// Do not silently accept an optional nonzero vendor speed/accel command.
bool UnsupportedMotionOptions(const cJSON* root) {
    for (const char* key : {"spd", "acc"}) {
        const cJSON* item = cJSON_GetObjectItemCaseSensitive(root, key);
        if (item != nullptr &&
            (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble) ||
             item->valuedouble != 0.0)) {
            return true;
        }
    }
    return false;
}

bool ValidJointTarget(const JointAngles& candidate) {
    ServoPositions positions{};
    return JointMapper::ToServoPositions(candidate, positions);
}

}  // namespace

ArmCommandInterface::ArmCommandInterface(MotorInterface& motor) noexcept
    : motor_(motor) {}

ArmCommandInterface::CommandResult
ArmCommandInterface::HandleJsonCommand(const char* json) {
    if (json == nullptr) return CommandResult::INVALID_JSON;
    const std::size_t length = std::strlen(json);
    if (length == 0 || length > kMaxJsonBytes) {
        return CommandResult::INVALID_JSON;
    }

    const char* parse_end = nullptr;
    cJSON* root = cJSON_ParseWithOpts(json, &parse_end, 1);
    if (root == nullptr) return CommandResult::INVALID_JSON;

    CommandResult result = CommandResult::INVALID_JSON;

    do {
        if (!cJSON_IsObject(root)) break;

        double t = 0.0;
        if (!ReadFinite(root, "T", t) || std::floor(t) != t) break;

        if (t == 0.0) {
            RequestStop();
            result = CommandResult::ACCEPTED;
            break;
        }

// T=218: reserved supervised initialization request for future SBC-KCF.
// Until real Homing + mechanical calibration + recovery coordination exists,
// always reject: never ARM, move, write offsets, or claim initialized.
if (t == 218.0)
{
    double cmd = 0.0;
    if (!ReadFinite(root, "cmd", cmd) || cmd != 1.0)
        result = CommandResult::INVALID_TARGET;
    else
        result = CommandResult::MOTOR_UNAVAILABLE;
    break;
}

// T=215: explicit no-park Servo OFF bench request. This is NOT a
// manufacturer park command and may allow gravity-driven motion.
if (t == 215.0)
{
    double cmd = 0.0;
    if (!ReadFinite(root, "cmd", cmd) || cmd != 0.0)
    {
        result = CommandResult::INVALID_TARGET;
        break;
    }
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_TORQUE_WRITE_ENABLE
    const MotorInterfaceState state = motor_.GetState();
    if (state != MotorInterfaceState::ARMED &&
        state != MotorInterfaceState::ARMING &&
        state != MotorInterfaceState::BOOT_RECOVERY)
    {
        result = CommandResult::MOTOR_UNAVAILABLE;
        break;
    }
    RequestStop();
    result = CommandResult::ACCEPTED;
#else
    result = CommandResult::MOTOR_UNAVAILABLE;
#endif
    break;
}

// T=217: explicit staged HOME. cmd=1 BASE_ONLY, cmd=2 FULL.
// Both require an intentional firmware build gate. Full HOME additionally
// requires a separate compile-time opt-in for ID13 shoulder torque release.
if (t == 217.0)
{
    double cmd = 0.0;
    if (!ReadFinite(root, "cmd", cmd) || (cmd != 1.0 && cmd != 2.0))
    { result = CommandResult::INVALID_TARGET; break; }
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_HOME_EXECUTION_ENABLE && MOTOR_TORQUE_WRITE_ENABLE && MOTOR_POSITION_OUTPUT_ENABLE
    MotorCommandFrame preview{};
    if (motor_.GetState() != MotorInterfaceState::ARMED ||
        !motor_.PreviewPositionHome(preview))
    { result = CommandResult::MOTOR_UNAVAILABLE; break; }
    const auto scope = cmd == 1.0 ?
        MotorInterface::HomeScope::BASE_ONLY : MotorInterface::HomeScope::FULL;
    if (!motor_.RequestServoHomeScoped(scope))
    { result = CommandResult::MOTOR_UNAVAILABLE; break; }
    has_target_ = false;
    last_command_us_ = 0;
    last_publish_us_ = 0;
    result = CommandResult::ACCEPTED;
#else
    result = CommandResult::MOTOR_UNAVAILABLE;
#endif
    break;
}

// T=228: explicit HOME -> current pose FAULT_HOLD request.
// Does not torque-off. Can fail if ID13 is off or communication uncertain.
if (t == 228.0)
{
    double cmd = 0.0;
    if (!ReadFinite(root, "cmd", cmd) || cmd != 1.0)
    { result = CommandResult::INVALID_TARGET; break; }
    result = motor_.RequestHomeHoldAbort() ?
        CommandResult::ACCEPTED : CommandResult::MOTOR_UNAVAILABLE;
    break;
}

// T=210: Servo Torque / ARM-DISARM control
if (t == 210.0)
{
    double cmd = 0.0;

    if (!ReadFinite(root, "cmd", cmd) ||
        (cmd != 0.0 && cmd != 1.0))
    {
        result = CommandResult::INVALID_TARGET;
        break;
    }

    // Vendor-style T210 OFF parks first; emergency T0 skips park.
    if (cmd == 0.0)
    {
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
        if (motor_.GetState() != MotorInterfaceState::ARMED ||
            !MOTOR_VENDOR_SHOULDER_PARK_ENABLE)
        {
            result = CommandResult::MOTOR_UNAVAILABLE;
            break;
        }
        has_target_ = false;
        last_publish_us_ = 0;
        last_command_us_ = 0;
        motor_.RequestServoPark();
#else
        RequestStop();
#endif
        result = CommandResult::ACCEPTED;
        break;
    }

    // ARM: disabled until physical safety validation.
    #if MOTOR_TORQUE_WRITE_ENABLE == 0
        result = CommandResult::MOTOR_UNAVAILABLE;
        break;
    #else
#if MOTOR_HARDWARE_CALIBRATION_TEST_ENABLE
        if (motor_.IsHardwareCalibrationBlocked()) { result = CommandResult::MOTOR_UNAVAILABLE; break; }
#endif
        if (motor_.IsRegisterDiagnosticsBusy() ||
            motor_.GetState() != MotorInterfaceState::DISARMED
#if MOTOR_CONTROL_MODE != MOTOR_CONTROL_POSITION
            || !has_target_
#endif
        )
        {
            result = CommandResult::MOTOR_UNAVAILABLE;
            break;
        }

#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
        // MotorInterface captures fresh encoder position as first hold.
        has_target_ = false;
        last_publish_us_ = 0;
        last_command_us_ = 0;
#else
        const int64_t now_us = esp_timer_get_time();
        if (last_command_us_ <= 0 ||
            now_us - last_command_us_ >= kCommandTimeoutUs)
        {
            RequestStop();
            result = CommandResult::MOTOR_UNAVAILABLE;
            break;
        }
        if (!motor_.SetJointTargets(target_joints_))
        {
            result = CommandResult::INVALID_TARGET;
            break;
        }
        last_publish_us_ = now_us;
#endif

        motor_.RequestServoOn();

        // Request accepted, not confirmation of physical ARM.
        result = CommandResult::ACCEPTED;
        break;
    #endif
    }



#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
        if (t == 102.0) {
            // Strict joint-space request: never accept hidden speed/register fields.
            unsigned fields=0;
            bool schema=true;
            for (const cJSON* field=root->child; field; field=field->next) {
                ++fields;
                if (!field->string || (std::strcmp(field->string,"T") &&
                    std::strcmp(field->string,"base") && std::strcmp(field->string,"shoulder") &&
                    std::strcmp(field->string,"elbow") && std::strcmp(field->string,"wrist") &&
                    std::strcmp(field->string,"roll") && std::strcmp(field->string,"hand"))) schema=false;
            }
            JointAngles candidate{};
            if (!schema || fields!=7 || !ReadFloat(root,"base",candidate.base) ||
                !ReadFloat(root,"shoulder",candidate.shoulder) || !ReadFloat(root,"elbow",candidate.elbow) ||
                !ReadFloat(root,"wrist",candidate.wrist) || !ReadFloat(root,"roll",candidate.roll) ||
                !ReadFloat(root,"hand",candidate.gripper) || !ValidJointTarget(candidate)) {
                result=CommandResult::INVALID_TARGET; break;
            }
            result=motor_.RequestPositionMove(candidate) ? CommandResult::ACCEPTED : CommandResult::MOTOR_UNAVAILABLE;
            break;
        }
        if (t == 1041.0) { result=CommandResult::MOTOR_UNAVAILABLE; break; }
#endif
        if (t != 102.0 && t != 1041.0) {
            result = CommandResult::UNSUPPORTED_COMMAND;
            break;
        }

        // The ESP32 owns readiness; an SBC cannot bypass this by
        // sending a syntactically valid joint or Cartesian target.
        if (!motor_.CanExecuteMove()) {
            result = CommandResult::MOTOR_UNAVAILABLE;
            break;
        }

        if (UnsupportedMotionOptions(root)) {
            result = CommandResult::UNSUPPORTED_COMMAND;
            break;
        }

        const MotorInterfaceState state = motor_.GetState();
        if (state == MotorInterfaceState::INIT ||
            state == MotorInterfaceState::ERROR) {
            result = CommandResult::MOTOR_UNAVAILABLE;
            break;
        }

        JointAngles candidate{};

        if (t == 102.0) {
            // Vendor: T=102 {"base","shoulder","elbow","wrist","roll","hand"}.
            if (!ReadFloat(root, "base", candidate.base) ||
                !ReadFloat(root, "shoulder", candidate.shoulder) ||
                !ReadFloat(root, "elbow", candidate.elbow) ||
                !ReadFloat(root, "wrist", candidate.wrist) ||
                !ReadFloat(root, "roll", candidate.roll) ||
                !ReadFloat(root, "hand", candidate.gripper) ||
                !ValidJointTarget(candidate)) {
                result = CommandResult::INVALID_TARGET;
                break;
            }
        } else {
            ArmPose target{};
            if (!ReadFinite(root, "x", target.x) ||
                !ReadFinite(root, "y", target.y) ||
                !ReadFinite(root, "z", target.z) ||
                !ReadFinite(root, "t", target.t) ||
                !ReadFinite(root, "r", target.r) ||
                !ReadFinite(root, "g", target.g) ||
                !ArmKinematics::Inverse(target, candidate)) {
                result = CommandResult::INVALID_TARGET;
                break;
            }
        }

        // Commit only after the complete command passes validation.
        target_joints_ = candidate;
        has_target_ = true;

        last_command_us_ = esp_timer_get_time();
        last_publish_us_ = 0;// Publish at next Process().
        result = CommandResult::ACCEPTED;
    } while (false);

    cJSON_Delete(root);
    return result;
}

void ArmCommandInterface::Process()
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    return; // Reject stale goal refresh throughout Servo ON/OFF testing.
#endif
    if (!has_target_)
        return;

    const int64_t now_us = esp_timer_get_time();

    // Upper command freshness check
    if (now_us - last_command_us_ >= kCommandTimeoutUs)
    {
        RequestStop();
        return;
    }

    const MotorInterfaceState state = motor_.GetState();

    if (state != MotorInterfaceState::DISARMED &&
        state != MotorInterfaceState::ARMED)
    {
        return;
    }

    if (last_publish_us_ != 0 &&
        now_us - last_publish_us_ < kPublishPeriodUs)
    {
        return;
    }

    if (!motor_.SetJointTargets(target_joints_))
    {
        RequestStop();
        return;
    }

    last_publish_us_ = now_us;
}

bool ArmCommandInterface::BuildFeedbackJson(char* output,
                                             std::size_t capacity) {
    if (output == nullptr || capacity == 0) return false;
    output[0] = '\0';

    JointAngles joints{};
    if (!motor_.GetJointFeedback(joints)) return false;

    ArmPose pose{};
    if (!ArmKinematics::Forward(joints, pose)) return false;

    // T=105 is used by the manufacturer to request position feedback.
    // This reply is a minimal custom subset, not a wire-compatible
    // reproduction of the vendor's full feedback payload.
    const int len = std::snprintf(
        output, capacity,
        "{\"T\":105,\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,"
        "\"t\":%.6f,\"r\":%.6f,\"g\":%.6f}",
        pose.x, pose.y, pose.z, pose.t, pose.r, pose.g
    );

    if (len < 0 || static_cast<std::size_t>(len) >= capacity) {
        output[0] = '\0';
        return false;
    }
    return true;
}

void ArmCommandInterface::RequestStop()
{
    has_target_ = false;
    last_publish_us_ = 0;
    last_command_us_ = 0;

    motor_.RequestServoOff();
}