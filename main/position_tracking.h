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
    void CalculateErrors() {
        target_error = final_goal - present_position;
        tracking_error = commanded_goal - present_position;
        feedback_age_us = feedback_valid ? timestamp_us - feedback_timestamp_us : -1;
    }
};
struct View {
    Sample sample{};
    uint32_t oldest_seq = 0, newest_seq = 0, run = 0;
    uint16_t count = 0;
    bool found = false, frozen = false;
};
class Recorder {
public:
    static constexpr size_t CAPACITY = 128;
    static constexpr int64_t INTERVAL_US = 20000;
    static constexpr uint8_t SERVO_ID = 14; // compile-time selection, 11..17
    static_assert(SERVO_ID >= 11 && SERVO_ID <= 17);
    bool Start() {
        if (frozen_) return false;
        count_ = 0; head_ = 0; last_record_us_ = 0; ++run_;
        tx_valid_ = false; tx_status_ = TxStatus::NONE;
        tx_goal_ = 0; tx_time_ = 0;
        return true;
    }
    void Tx(int32_t goal, bool success, int64_t time) {
        if (frozen_) return;
        tx_status_ = success ? TxStatus::SENT : TxStatus::FAILED;
        if (success) { tx_goal_ = goal; tx_time_ = time; tx_valid_ = true; }
    }
    void Append(Sample s, bool force = false, bool freeze = false) {
        if (frozen_) return;
        if (!force && count_ && s.timestamp_us - last_record_us_ < INTERVAL_US) return;
        s.last_tx_goal = tx_goal_; s.tx_timestamp_us = tx_time_;
        s.tx_valid = tx_valid_; s.tx_status = tx_status_;
        s.CalculateErrors(); s.seq = ++sequence_; s.run = run_;
        entries_[head_] = s; head_ = (head_ + 1) % CAPACITY;
        if (count_ < CAPACITY) ++count_;
        last_record_us_ = s.timestamp_us; frozen_ = freeze;
    }
    View Read(uint32_t seq = 0) const {
        View v{}; v.count = count_; v.frozen = frozen_; v.run = run_;
        if (!count_) return v;
        const size_t oldest = (head_ + CAPACITY - count_) % CAPACITY;
        v.oldest_seq = entries_[oldest].seq;
        v.newest_seq = entries_[(head_ + CAPACITY - 1) % CAPACITY].seq;
        if (!seq) seq = v.newest_seq;
        // Unsigned distance also handles uint32 sequence wrap.
        const uint32_t offset = seq - v.oldest_seq;
        if (offset >= count_) return v;
        v.sample = entries_[(oldest + offset) % CAPACITY]; v.found = true;
        return v;
    }
private:
    std::array<Sample, CAPACITY> entries_{};
    size_t head_ = 0;
    uint16_t count_ = 0;
    uint32_t sequence_ = 0, run_ = 0;
    int64_t last_record_us_ = 0, tx_time_ = 0;
    int32_t tx_goal_ = 0;
    TxStatus tx_status_ = TxStatus::NONE;
    bool frozen_ = false, tx_valid_ = false;
};
static_assert(sizeof(Recorder) <= 16384, "Position tracking RAM budget exceeded");

// Single-sample bounded JSON, formatted by console task after unlocking.
inline bool Format(const View& v, char* out, size_t size) {
    const auto& s = v.sample;
    const int n = std::snprintf(out, size,
        "{\"T\":232,\"ok\":%s,\"count\":%u,\"oldest_seq\":%lu,\"newest_seq\":%lu,"
        "\"run\":%lu,\"frozen\":%s,\"sample\":",
        v.found ? "true" : "false", unsigned(v.count),
        (unsigned long)v.oldest_seq, (unsigned long)v.newest_seq,
        (unsigned long)v.run, v.frozen ? "true" : "false");
    if (n < 0 || size_t(n) >= size) return false;
    const int m = !v.found ? std::snprintf(out+n, size-n, "null}") :
        std::snprintf(out+n, size-n,
        "{\"seq\":%lu,\"timestamp_us\":%lld,\"operation\":%u,\"phase\":%u,\"stage\":%u,"
        "\"servo_id\":%u,\"final_goal\":%ld,\"commanded_goal\":%ld,\"command_valid\":%s,"
        "\"last_tx_goal\":%ld,\"tx_status\":%u,\"tx_valid\":%s,\"tx_timestamp_us\":%lld,"
        "\"servo_goal_readback\":null,\"present_position\":%ld,\"present_velocity\":%ld,"
        "\"present_current\":%ld,\"feedback_valid\":%s,\"feedback_timestamp_us\":%lld,"
        "\"feedback_age_us\":%lld,\"target_error\":%ld,\"tracking_error\":%ld,"
        "\"stable_count\":%u,\"comm_state\":%u,\"reason\":%u,\"terminal\":%s}}",
        (unsigned long)s.seq, (long long)s.timestamp_us, unsigned(s.operation), unsigned(s.phase),
        unsigned(s.stage), unsigned(s.servo_id), (long)s.final_goal, (long)s.commanded_goal,
        s.command_valid ? "true" : "false", (long)s.last_tx_goal, unsigned(s.tx_status),
        s.tx_valid ? "true" : "false", (long long)s.tx_timestamp_us,
        (long)s.present_position, (long)s.present_velocity, (long)s.present_current,
        s.feedback_valid ? "true" : "false", (long long)s.feedback_timestamp_us,
        (long long)s.feedback_age_us, (long)s.target_error, (long)s.tracking_error,
        unsigned(s.stable_count), unsigned(s.comm_state), unsigned(s.reason), s.terminal ? "true" : "false");
    return m >= 0 && size_t(m) < size-size_t(n);
}
} // namespace tracking
