#pragma once
#include "st3215_register_diagnostics.h"
#include <cstring>

#ifndef MOTOR_HARDWARE_CALIBRATION_TEST_ENABLE
#define MOTOR_HARDWARE_CALIBRATION_TEST_ENABLE 0
#endif

namespace hardware_calibration {
// A maintenance image cannot ARM/HOME/PARK/MOVE even after MCU reboot.
inline constexpr bool MaintenanceImage = MOTOR_HARDWARE_CALIBRATION_TEST_ENABLE != 0;
inline bool ValidID(uint8_t id) { return id >= 11 && id <= 17 && id != 12 && id != 13; }
inline constexpr servo_diagnostics::Register REGISTERS[] = {
    {"firmware_major",0,1,false},{"firmware_minor",1,1,false},
    {"servo_version_major",3,1,false},{"servo_version_minor",4,1,false},
    {"position_offset_raw",31,2,true},{"eeprom_lock",55,1,false},
    {"present_position",56,2,false},{"goal_position",42,2,false},
    {"present_speed_raw",58,2,false},{"servo_status",65,1,false},
    {"operating_mode",33,1,true},{"torque_enable",40,1,false}
};
inline constexpr size_t COUNT = sizeof(REGISTERS)/sizeof(REGISTERS[0]);
using Samples = std::array<servo_diagnostics::Value, COUNT>;
// 30 ms communication watchdog + 2 ms RX drain + scheduler margin.
// Parameter/control conflicts are rejected, never silently polled by this owner.
inline constexpr int64_t UART_ACQUIRE_TIMEOUT_US = 50000;
struct Admission {
    int motor_state=0, comm_state=0, current_motor_index=0, parameter_result=0, servo_request=0;
    bool valid=false, torque_off_verified=false, register_diagnostic_busy=false;
    bool arm_preview_pending=false, trial_active=false, trial_consumed=false;
};
struct Snapshot {
    uint32_t sequence = 0;
    uint8_t id = 0;
    const char* status = "IDLE";
    const char* reason = "NONE";
    bool active = false, coordinate_uncertain = false;
    int64_t requested_us = 0, completed_us = 0;
    int64_t uart_acquired_us=0, evaluated_us=0, execution_started_us=0;
    Admission admission{};
    Samples before{}, after{};
    ST3215ParameterFSM::CalibrationWriteSnapshot write{};
};

class Trial {
public:
    bool Begin(uint8_t id, uint32_t seq, int64_t now, bool approved, bool allowed) {
        if (s_.active || consumed_ || !ValidID(id) || !approved || !allowed) return false;
        s_ = {}; s_.id = id; s_.sequence = seq; s_.requested_us = now;
        s_.active = true; s_.status = "PRE_READ";
        index_ = 0; waiting_ = false; after_ = false; write_wait_ = false;
        write_unknown_ = write_failed_ = false; post_due_ = 0;
        return true;
    }
    bool Active() const { return s_.active; }
    bool Consumed() const { return consumed_; }
    Snapshot Get() const { return s_; }
    void Reject(const char* reason, int64_t now) { Finish("REJECTED", reason, now); }
    // Called only while ServoTask owns an idle bus; keeps ownership through the trial.
    void Poll(ST3215ParameterFSM& fsm, int64_t now, bool allowed) {
        if (!s_.active) return;
        if (write_wait_) {
            if (!allowed) fsm.CancelHardwareCalibrationBeforeWrite();
            const auto result = fsm.Poll();
            s_.write = fsm.GetCalibrationWriteSnapshot();
            s_.coordinate_uncertain = s_.write.tx_attempted;
            if (result == ST3215ParameterFSM::Result::BUSY) return;
            write_wait_ = false;
            if (!s_.write.tx_attempted) { Finish("WRITE_FAILED", "TORQUE_RECHECK_OR_TX_PREPARATION_FAILED", now); return; }
            write_unknown_ = !s_.write.tx_complete || !s_.write.ack_received;
            write_failed_ = s_.write.ack_received && s_.write.response_error != 0;
            after_ = true; index_ = 0;
            s_.status = "POST_READ";
            post_due_ = now + 20000; // quiet boundary after ACK/timeout; not proof of completion
            return;
        }
        if (waiting_) {
            if (fsm.Poll() == ST3215ParameterFSM::Result::BUSY) return;
            const auto raw = fsm.GetRawReadSnapshot();
            auto& value = (after_ ? s_.after : s_.before)[index_];
            value = {raw.value, raw.completed_us, raw.error, raw.valid, true};
            waiting_ = false;
            if (!raw.valid) { Finish(after_ ? "POST_READ_FAILED" : "PRE_READ_FAILED", servo_diagnostics::ErrorName(raw.error), now); return; }
            ++index_;
        }
        if (now - s_.requested_us > 2000000) {
            Finish(s_.coordinate_uncertain ? "RESPONSE_UNCERTAIN" : "PRE_READ_FAILED", "TRIAL_TIMEOUT", now); return;
        }
        if (!after_ && !allowed) { Finish("REJECTED", "STATE_OR_CONTROL_CHANGED", now); return; }
        if (now < post_due_) return;
        if (index_ == COUNT) {
            if (after_) {
                const bool checked = s_.after[6].raw == 2048 && s_.after[9].raw == 0 &&
                    s_.after[10].raw == 0 && s_.after[11].raw == 0 &&
                    s_.after[5].raw == s_.before[5].raw &&
                    servo_diagnostics::DecodePositionOffset(s_.after[4].raw).valid;
                Finish(write_unknown_ ? "RESPONSE_UNCERTAIN" : write_failed_ ? "WRITE_FAILED" :
                       checked ? "POST_VERIFIED" : "POST_MISMATCH",
                       write_unknown_ ? "WRITE_RESULT_UNKNOWN_NO_RETRY" : write_failed_ ? "SERVO_ACK_ERROR" :
                       checked ? "READBACK_OBSERVED_NOT_2047_ALIGNMENT" : "READBACK_NOT_EXPECTED", now);
                return;
            }
            if (s_.before[11].raw != 0 || s_.before[10].raw != 0 || s_.before[9].raw != 0 ||
                s_.before[6].raw > 4095 || !servo_diagnostics::DecodePositionOffset(s_.before[4].raw).valid) {
                Finish("REJECTED", "TORQUE_MODE_STATUS_OR_POSITION", now); return;
            }
            if (fsm.BeginHardwareCalibration(s_.id, true) != ESP_OK) {
                Finish("WRITE_FAILED", "PARAMETER_BUSY", now); return;
            }
            // One trial only after entering the write path; no automatic replay.
            consumed_ = true; write_wait_ = true; s_.status = "WRITE_PENDING";
            fsm.Poll(); s_.write = fsm.GetCalibrationWriteSnapshot();
            return;
        }
        const auto& reg = REGISTERS[index_];
        const auto err = fsm.BeginRawRead(s_.id, reg.address, reg.size);
        if (err != ESP_OK) {
            auto& v = (after_ ? s_.after : s_.before)[index_]; v.attempted = true; v.error = err;
            Finish(after_ ? "POST_READ_FAILED" : "PRE_READ_FAILED", servo_diagnostics::ErrorName(err), now); return;
        }
        waiting_ = true; fsm.Poll();
    }
private:
    void Finish(const char* status, const char* reason, int64_t now) {
        s_.status = status; s_.reason = reason; s_.active = false; s_.completed_us = now;
    }
    Snapshot s_{};
    size_t index_ = 0;
    bool waiting_ = false, after_ = false, write_wait_ = false, consumed_ = false;
    bool write_unknown_ = false, write_failed_ = false;
    int64_t post_due_ = 0;
};

inline constexpr size_t JSON_CAPACITY = 6144;
inline bool Format(const Snapshot& s, char* out, size_t capacity) {
    size_t used = 0; bool valid = true;
    auto add = [&](const char* fmt, ...) {
        if (!valid) return;
        va_list args; va_start(args, fmt);
        const int n = std::vsnprintf(out + used, capacity - used, fmt, args); va_end(args);
        if (n < 0 || size_t(n) >= capacity - used) valid = false; else used += size_t(n);
    };
    add("{\"T\":242,\"id\":%u,\"request_seq\":%lu,\"status\":\"%s\",\"reason\":\"%s\",\"active\":%s,\"test_enabled\":%s,\"motion_blocked\":%s,\"coordinate_uncertain\":%s,\"requested_us\":%lld,\"completed_us\":%lld,\"expected_vendor_position\":2048,\"coordinate_alignment_verified\":false,\"write\":{\"id\":%u,\"address\":40,\"value\":128,\"tx_attempted\":%s,\"tx_complete\":%s,\"ack_received\":%s,\"response_id\":%u,\"response_error\":%u,\"error\":\"%s\",\"timeout\":%s,\"started_us\":%lld,\"tx_us\":%lld,\"completed_us\":%lld}",
        unsigned(s.id), (unsigned long)s.sequence, s.status, s.reason, s.active?"true":"false",
        MaintenanceImage?"true":"false", MaintenanceImage?"true":"false", s.coordinate_uncertain?"true":"false",
        (long long)s.requested_us, (long long)s.completed_us, unsigned(s.write.id),
        s.write.tx_attempted?"true":"false", s.write.tx_complete?"true":"false", s.write.ack_received?"true":"false",
        unsigned(s.write.response_id), unsigned(s.write.response_error), servo_diagnostics::ErrorName(s.write.error),
        s.write.error==ESP_ERR_TIMEOUT?"true":"false", (long long)s.write.started_us, (long long)s.write.tx_us, (long long)s.write.completed_us);
    add(",\"uart_acquired_us\":%lld,\"execution_started_us\":%lld,\"evaluated_us\":%lld,\"admission\":{\"valid\":%s,\"motor_state\":%d,\"torque_off_verified\":%s,\"comm_state\":%d,\"current_motor_index\":%d,\"parameter_result\":%d,\"register_diagnostic_busy\":%s,\"servo_request\":%d,\"arm_preview_pending\":%s,\"trial_active\":%s,\"trial_consumed\":%s}",
        (long long)s.uart_acquired_us,(long long)s.execution_started_us,(long long)s.evaluated_us,
        s.admission.valid?"true":"false",s.admission.motor_state,s.admission.torque_off_verified?"true":"false",
        s.admission.comm_state,s.admission.current_motor_index,s.admission.parameter_result,
        s.admission.register_diagnostic_busy?"true":"false",s.admission.servo_request,
        s.admission.arm_preview_pending?"true":"false",s.admission.trial_active?"true":"false",s.admission.trial_consumed?"true":"false");
    for (int side=0; side<2; ++side) {
        const auto& samples = side ? s.after : s.before;
        add(",\"%s\":{\"values\":{", side?"after":"before");
        for (size_t i=0; i<COUNT; ++i) {
            add("%s\"%s\":",i?",":"",REGISTERS[i].name);
            if(samples[i].valid) add("%u",unsigned(samples[i].raw)); else add("null");
        }
        const auto decoded=servo_diagnostics::DecodePositionOffset(samples[4].raw);
        add(",\"position_offset\":");
        if(samples[4].valid && decoded.valid) add("%d",decoded.value); else add("null");
        add("},\"position_offset_encoding\":\"%s\",\"sampled_us\":{",samples[4].valid?decoded.encoding:"NOT_READ");
        for(size_t i=0;i<COUNT;++i) add("%s\"%s\":%lld",i?",":"",REGISTERS[i].name,(long long)samples[i].sampled_us);
        add("},\"errors\":{"); bool comma=false;
        for(size_t i=0;i<COUNT;++i) if(!samples[i].valid) {
            add("%s\"%s\":\"%s\"",comma?",":"",REGISTERS[i].name,samples[i].attempted?servo_diagnostics::ErrorName(samples[i].error):"NOT_READ"); comma=true;
        }
        add("}}");
    }
    add("}"); return valid;
}
}
