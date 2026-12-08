#pragma once
#include "st3215_parameter_fsm.h"
#include <array>
#include <cstdio>
#include <cstdarg>

namespace servo_diagnostics {
inline constexpr size_t JSON_CAPACITY = 3072;
enum class Status : uint8_t { IDLE, ACCEPTED, BUSY, COMPLETE, FAILED, NOT_ALLOWED };
inline const char* Name(Status s) {
    switch(s) {
    case Status::IDLE:return "IDLE"; case Status::ACCEPTED:return "ACCEPTED";
    case Status::BUSY:return "BUSY"; case Status::COMPLETE:return "COMPLETE";
    case Status::FAILED:return "FAILED"; case Status::NOT_ALLOWED:return "NOT_ALLOWED";
    } return "FAILED";
}
inline const char* ErrorName(esp_err_t err) {
    if (err == ESP_OK) return "OK";
    if (err == ESP_ERR_TIMEOUT) return "TIMEOUT";
    if (err == ESP_ERR_INVALID_RESPONSE || err == ESP_ERR_INVALID_CRC || err == ESP_ERR_INVALID_SIZE) return "INVALID_RESPONSE";
    if (err == ESP_ERR_NOT_SUPPORTED) return "UNSUPPORTED";
    if (err == ESP_ERR_INVALID_STATE) return "NOT_ALLOWED";
    return "IO_ERROR";
}
struct Value { uint16_t raw = 0; int64_t sampled_us = 0; esp_err_t error = ESP_OK; bool valid = false, attempted = false; };
struct Snapshot {
    uint32_t sequence = 0;
    uint8_t id = 0;
    Status status = Status::IDLE;
    int64_t requested_us = 0, completed_us = 0;
    std::array<Value, REGISTER_COUNT> values{};
    const char* reason = "NONE"; // static string literals only
};
// ServoTask-only coordinator. Never accesses UART except through ParameterFSM.
class Reader {
public:
    void Begin(uint8_t id, uint32_t sequence, int64_t now) {
        snapshot_ = {}; snapshot_.id = id; snapshot_.sequence = sequence;
        snapshot_.requested_us = now; snapshot_.status = Status::ACCEPTED;
        index_ = 0; waiting_ = false; recovery_ = false; next_us_ = 0;
    }
    bool Active() const { return snapshot_.status == Status::ACCEPTED || snapshot_.status == Status::BUSY; }
    Snapshot Get() const { return snapshot_; }
    bool NeedsRecovery() const { return recovery_; }
    // True: this iteration belongs to the diagnostic transaction. False: normal
    // communication can progress. Never preempt an outstanding feedback read.
    bool Poll(ST3215ParameterFSM& fsm, int64_t now, bool allowed, bool idle, bool control_pending) {
        if (!Active()) return false;
        if (waiting_) {
            auto result = fsm.Poll();
            if (result == ST3215ParameterFSM::Result::BUSY) return true;
            const auto raw = fsm.GetRawReadSnapshot();
            const int64_t finished_us = raw.completed_us > now ? raw.completed_us : now;
            auto& value = snapshot_.values[index_];
            value = {raw.value, raw.completed_us, raw.error, raw.valid, true};
            waiting_ = false;
            if (!raw.valid) { recovery_ = true; Finish(Status::FAILED, ErrorName(raw.error), finished_us); return true; }
            if (!allowed || control_pending) { Finish(Status::FAILED, "CONTROL_PENDING_OR_STATE_CHANGED", finished_us); return true; }
            ++index_;
            if (index_ == REGISTER_COUNT) Finish(Status::COMPLETE, "NONE", finished_us);
            next_us_ = finished_us + 10000; // yield between reads; feedback retains priority
            return true;
        }
        if (now - snapshot_.requested_us >= 2000000) { Finish(Status::FAILED, "DIAGNOSTIC_TIMEOUT", now); return false; }
        if (!allowed || control_pending) { Finish(Status::NOT_ALLOWED, "CONTROL_PENDING_OR_STATE_CHANGED", now); return false; }
        if (!idle || now < next_us_) return false;
        if (fsm.GetResult() == ST3215ParameterFSM::Result::BUSY) {
            Finish(Status::FAILED, "PARAMETER_BUSY", now); return false;
        }
        const auto& reg = REGISTERS[index_];
        const esp_err_t error = fsm.BeginRawRead(snapshot_.id, reg.address, reg.size);
        if (error != ESP_OK) {
            snapshot_.values[index_].attempted = true; snapshot_.values[index_].error = error;
            Finish(Status::FAILED, ErrorName(error), now); return false;
        }
        snapshot_.status = Status::BUSY; waiting_ = true;
        // Begin only prepares the read; Poll sends it, using existing TX policy.
        fsm.Poll();
        return true;
    }
private:
    void Finish(Status status, const char* reason, int64_t now) {
        snapshot_.status = status; snapshot_.reason = reason; snapshot_.completed_us = now;
    }
    Snapshot snapshot_{};
    size_t index_ = 0;
    bool waiting_ = false, recovery_ = false;
    int64_t next_us_ = 0;
};
// CommandTask-only bounded formatter. No JSON or heap work in ServoTask.
inline bool Format(const Snapshot& s, char* out, size_t capacity) {
    size_t used = 0; bool valid = true;
    const auto add = [&](const char* format, ...) {
        if (!valid) return;
        va_list args; va_start(args, format);
        const int n = std::vsnprintf(out+used, capacity-used, format, args); va_end(args);
        if (n < 0 || size_t(n) >= capacity-used) valid = false; else used += size_t(n);
    };
    add("{\"T\":233,\"ok\":%s,\"id\":%u,\"request_seq\":%lu,\"status\":\"%s\",\"active\":%s,\"requested_us\":%lld,\"completed_us\":%lld,\"reason\":\"%s\",\"values\":{",
        s.status == Status::COMPLETE ? "true" : "false", unsigned(s.id), (unsigned long)s.sequence,
        Name(s.status), ((s.status == Status::ACCEPTED || s.status == Status::BUSY) && !s.completed_us) ? "true":"false", (long long)s.requested_us, (long long)s.completed_us, s.reason);
    for(size_t i=0;i<REGISTER_COUNT;++i) {
        add("%s\"%s\":",i ? ",":"",REGISTERS[i].name);
        if(s.values[i].valid) add("%u",unsigned(s.values[i].raw)); else add("null");
    }
    const auto& raw_offset = s.values[POSITION_OFFSET_INDEX];
    const auto offset = DecodePositionOffset(raw_offset.raw);
    add(",\"position_offset\":");
    if (raw_offset.valid && offset.valid) add("%d", offset.value); else add("null");
    add(",\"velocity_limit\":null},\"position_offset_encoding\":\"%s\",\"sampled_us\":{",
        raw_offset.valid ? offset.encoding : "NOT_READ");
    for(size_t i=0;i<REGISTER_COUNT;++i) add("%s\"%s\":%lld",i?",":"",REGISTERS[i].name,(long long)s.values[i].sampled_us);
    add(",\"position_offset\":%lld", (long long)raw_offset.sampled_us);
    add("},\"errors\":{\"velocity_limit\":\"UNSUPPORTED\"");
    if (!raw_offset.valid || !offset.valid)
        add(",\"position_offset\":\"%s\"", !raw_offset.valid ?
            (raw_offset.attempted ? ErrorName(raw_offset.error) : "NOT_READ") : "INVALID_ENCODING");
    for(size_t i=0;i<REGISTER_COUNT;++i) if(!s.values[i].valid)
        add(",\"%s\":\"%s\"",REGISTERS[i].name,s.values[i].attempted ? ErrorName(s.values[i].error) : "NOT_READ");
    add("}}");
    return valid;
}
}
