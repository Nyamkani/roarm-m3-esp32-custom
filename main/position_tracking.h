#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

// No UART, heap, logging or platform dependencies. Caller serializes access.
namespace tracking {
enum class TxStatus : uint8_t { NONE, SENT, FAILED };
enum class Reason : uint8_t { NONE, TIMEOUT, TX_FAILED, ERROR_TRANSITION,
    FAULT_HOLD, OPERATOR_ABORT, TRACKING_OR_LIMIT };
struct Sample {
    int64_t timestamp_us = 0, tx_timestamp_us = 0;
    int64_t feedback_timestamp_us = 0, feedback_age_us = -1;
    uint32_t seq = 0, run = 0;
    int32_t final_goal = 0, commanded_goal = 0, last_tx_goal = 0;
    int32_t present_position = 0, present_velocity = 0, present_current = 0;
    int32_t target_error = 0, tracking_error = 0;
    uint8_t operation = 0, phase = 0, stage = 0, servo_id = 14;
    uint8_t stable_count = 0, comm_state = 0;
    TxStatus tx_status = TxStatus::NONE;
    Reason reason = Reason::NONE;
    bool command_valid = false, tx_valid = false, feedback_valid = false;
    bool terminal = false;
    uint8_t event_flags = 0; // 1=start, 2=phase/stage, 4=command goal, 8=periodic, 16=terminal
    void CalculateErrors() {
        target_error = final_goal - present_position;
        tracking_error = commanded_goal - present_position;
        feedback_age_us = feedback_valid ? timestamp_us - feedback_timestamp_us : -1;
    }
};
enum class RecordType : uint8_t { DETAILED, LONG_TERM };
struct View {
    Sample sample{};
    uint32_t oldest_seq = 0, newest_seq = 0, run = 0, evicted_run = 0, previous_run = 0;
    uint32_t overwritten = 0, dropped = 0;
    uint16_t count = 0;
    bool found = false, frozen = false, recording = false, completed = false;
    bool truncated = false;
    int64_t start_us = 0, end_us = 0;
    Reason terminal_reason = Reason::NONE;
    RecordType record_type = RecordType::DETAILED;
};
class Recorder {
public:
    static constexpr size_t CAPACITY = 128, LONG_CAPACITY = 256;
    static constexpr int64_t INTERVAL_US = 20000, LONG_INTERVAL_US = 3000000;
    static constexpr uint8_t SERVO_ID = 14;
    static_assert(SERVO_ID >= 11 && SERVO_ID <= 17);
    // Explicit new operation may use the second bank. A frozen bank is pinned
    // while normal runs reuse the other bank; two faults evict the older one.
    bool Start(bool new_operation = false) {
        if (bank().frozen && !new_operation) return false;
        unsigned next = current_;
        if (bank().run && (!banks_[1-current_].frozen || bank().frozen)) next = 1-current_;
        current_ = next;
        auto& b = bank();
        evicted_run_ = b.run;
        // Reset metadata only: never clear/copy the sample arrays in ServoTask.
        b.head = b.count = b.long_count = 0;
        b.run = ++run_; b.overwritten = b.dropped = 0;
        b.start = b.end = b.last = b.last_long = 0;
        b.frozen = b.completed = false; b.recording = true;
        b.reason = Reason::NONE;
        tx_valid_ = false; tx_status_ = TxStatus::NONE; tx_goal_ = 0; tx_time_ = 0;
        return true;
    }
    void Tx(int32_t goal, bool success, int64_t time) {
        if (!bank().recording) return;
        tx_status_ = success ? TxStatus::SENT : TxStatus::FAILED;
        if (success) { tx_goal_ = goal; tx_time_ = time; tx_valid_ = true; }
    }
    void Append(Sample s, bool force = false, bool freeze = false, bool events_only = false) {
        auto& b = bank();
        if (!b.recording) return;
        const Sample* previous = b.count ? &b.entries[(b.head+CAPACITY-1)%CAPACITY] : nullptr;
        const bool event = !previous || previous->phase != s.phase || previous->stage != s.stage ||
            previous->command_valid != s.command_valid ||
            (s.command_valid && s.commanded_goal == s.final_goal && previous->commanded_goal != s.final_goal);
        if (events_only && !event) return;
        if (!force && !event && b.count && s.timestamp_us-b.last < INTERVAL_US) return;
        s.last_tx_goal = tx_goal_; s.tx_timestamp_us = tx_time_;
        s.tx_valid = tx_valid_; s.tx_status = tx_status_;
        s.event_flags = (!previous ? 1 : 0) |
            (previous && (previous->phase != s.phase || previous->stage != s.stage) ? 2 : 0) |
            (s.command_valid && s.commanded_goal == s.final_goal && (!previous || previous->commanded_goal != s.final_goal) ? 4 : 0) |
            (s.terminal ? 16 : 0) | (!event ? 8 : 0);
        s.CalculateErrors(); s.seq = ++sequence_; s.run = b.run;
        if (!b.count) b.start = s.timestamp_us;
        b.entries[b.head] = s; b.head = (b.head+1)%CAPACITY;
        if (b.count < CAPACITY) ++b.count; else ++b.overwritten;
        b.last = s.timestamp_us;
        if (event || s.terminal || !b.long_count || s.timestamp_us-b.last_long >= LONG_INTERVAL_US) {
            // Reserve last slot for the terminal record. Never overwrite the
            // beginning of the long-term run when capacity is exhausted.
            if (b.long_count < LONG_CAPACITY-1 || (s.terminal && b.long_count < LONG_CAPACITY)) {
                Sample longitudinal = s; longitudinal.seq = ++long_sequence_;
                b.long_entries[b.long_count++] = longitudinal;
            } else ++b.dropped;
            b.last_long = s.timestamp_us;
        }
        if (s.terminal || freeze) {
            b.end = s.timestamp_us; b.reason = s.reason; b.recording = false;
            b.frozen = freeze; b.completed = !freeze && s.reason == Reason::NONE;
        }
    }
    View Read(uint32_t seq = 0, RecordType type = RecordType::DETAILED, uint32_t run = 0) const {
        const Bank* selected = &banks_[current_];
        if (run && selected->run != run) selected = &banks_[1-current_];
        View v{}; v.record_type = type; v.evicted_run = evicted_run_;
        v.previous_run = banks_[1-current_].run;
        if (run && selected->run != run) { v.run = run; return v; }
        const auto& b = *selected;
        v.run = b.run; v.frozen = b.frozen; v.recording = b.recording;
        v.completed = b.completed; v.start_us = b.start; v.end_us = b.end;
        v.terminal_reason = b.reason; v.overwritten = b.overwritten;
        v.dropped = b.dropped; v.truncated = b.dropped != 0;
        const bool longitudinal = type == RecordType::LONG_TERM;
        v.count = longitudinal ? b.long_count : b.count;
        if (!v.count) return v;
        const size_t oldest = longitudinal ? 0 : (b.head+CAPACITY-b.count)%CAPACITY;
        const auto at = [&](size_t offset) -> const Sample& {
            return longitudinal ? b.long_entries[offset] : b.entries[(oldest+offset)%CAPACITY];
        };
        v.oldest_seq = at(0).seq; v.newest_seq = at(v.count-1).seq;
        if (!seq) seq = v.newest_seq;
        const uint32_t offset = seq-v.oldest_seq;
        if (offset < v.count) { v.sample = at(offset); v.found = true; }
        return v;
    }
private:
    struct Bank {
        std::array<Sample, CAPACITY> entries{};
        std::array<Sample, LONG_CAPACITY> long_entries{};
        size_t head = 0;
        uint16_t count = 0, long_count = 0;
        uint32_t run = 0, overwritten = 0, dropped = 0;
        int64_t start = 0, end = 0, last = 0, last_long = 0;
        Reason reason = Reason::NONE;
        bool frozen = false, completed = false, recording = false;
    };
    Bank& bank() { return banks_[current_]; }
    std::array<Bank, 2> banks_{};
    unsigned current_ = 0;
    uint32_t sequence_ = 0, long_sequence_ = 0, run_ = 0, evicted_run_ = 0;
    int64_t tx_time_ = 0;
    int32_t tx_goal_ = 0;
    TxStatus tx_status_ = TxStatus::NONE;
    bool tx_valid_ = false;
};
static_assert(sizeof(Recorder) <= 70*1024, "Position tracking RAM budget exceeded");

// Single-sample bounded JSON, formatted by console task after unlocking.
inline bool Format(const View& v, char* out, size_t size) {
    const auto& s = v.sample;
    const int n = std::snprintf(out, size,
        "{\"T\":232,\"ok\":%s,\"count\":%u,\"oldest_seq\":%lu,\"newest_seq\":%lu,"
        "\"run\":%lu,\"frozen\":%s,"
        "\"record_type\":\"%s\",\"recording\":%s,\"completed\":%s,\"status\":\"%s\","
        "\"truncated\":%s,\"overwritten\":%lu,\"dropped\":%lu,\"evicted_run\":%lu,"
        "\"previous_run\":%lu,\"sample_valid\":%s,\"start_us\":%lld,\"end_us\":%lld,\"terminal_reason\":%u,\"sample\":",
        v.found ? "true" : "false", unsigned(v.count),
        (unsigned long)v.oldest_seq, (unsigned long)v.newest_seq,
        (unsigned long)v.run, v.frozen ? "true" : "false",
        v.record_type == RecordType::LONG_TERM ? "long_term" : "detailed",
        v.recording ? "true" : "false", v.completed ? "true" : "false",
        v.recording ? "RECORDING" : v.completed ? "COMPLETED" : v.frozen ? "FAILED" :
            v.end_us ? "FAILED" : "IDLE",
        v.truncated ? "true" : "false", (unsigned long)v.overwritten,
        (unsigned long)v.dropped, (unsigned long)v.evicted_run,
        (unsigned long)v.previous_run, v.found ? "true" : "false", (long long)v.start_us, (long long)v.end_us, unsigned(v.terminal_reason));
    if (n < 0 || size_t(n) >= size) return false;
    const int m = !v.found ? std::snprintf(out+n, size-n, "null}") :
        std::snprintf(out+n, size-n,
        "{\"seq\":%lu,\"timestamp_us\":%lld,\"operation\":%u,\"phase\":%u,\"stage\":%u,"
        "\"servo_id\":%u,\"final_goal\":%ld,\"commanded_goal\":%ld,\"command_valid\":%s,"
        "\"last_tx_goal\":%ld,\"tx_status\":%u,\"tx_valid\":%s,\"tx_timestamp_us\":%lld,"
        "\"servo_goal_readback\":null,\"present_position\":%ld,\"present_velocity\":%ld,"
        "\"present_current\":%ld,\"feedback_valid\":%s,\"feedback_timestamp_us\":%lld,"
        "\"feedback_age_us\":%lld,\"target_error\":%ld,\"tracking_error\":%ld,"
        "\"stable_count\":%u,\"comm_state\":%u,\"reason\":%u,\"terminal\":%s,\"event_flags\":%u}}",
        (unsigned long)s.seq, (long long)s.timestamp_us, unsigned(s.operation), unsigned(s.phase),
        unsigned(s.stage), unsigned(s.servo_id), (long)s.final_goal, (long)s.commanded_goal,
        s.command_valid ? "true" : "false", (long)s.last_tx_goal, unsigned(s.tx_status),
        s.tx_valid ? "true" : "false", (long long)s.tx_timestamp_us,
        (long)s.present_position, (long)s.present_velocity, (long)s.present_current,
        s.feedback_valid ? "true" : "false", (long long)s.feedback_timestamp_us,
        (long long)s.feedback_age_us, (long)s.target_error, (long)s.tracking_error,
        unsigned(s.stable_count), unsigned(s.comm_state), unsigned(s.reason), s.terminal ? "true" : "false", unsigned(s.event_flags));
    return m >= 0 && size_t(m) < size-size_t(n);
}
} // namespace tracking
