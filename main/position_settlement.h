#pragma once
#include <array>
#include <algorithm>
#include <cstdint>
#include <cstdlib>

// Shared position-arrival policy, not a mechanical limit or a torque guarantee.
namespace position_settlement {
inline constexpr int32_t POSITION_TOLERANCE = 10;
inline constexpr int32_t SETTLE_VELOCITY_LIMIT = 50;
inline constexpr int32_t SETTLE_POSITION_DELTA = 2;
inline constexpr int64_t SETTLE_DURATION_US = 200000;
struct Sample {
    int32_t goal = 0, commanded = 0, position = 0, velocity = 0;
    int64_t timestamp_us = 0;
    bool valid = false;
};
class Observer {
public:
    static constexpr unsigned COUNT = 7;
    // New operation/stage: previous transmissions cannot authorize completion.
    void Reset() { *this = Observer{}; }
    // Only the actually serialized servo IDs, after uart_wait_tx_done succeeds.
    // Repeated identical writes retain the first successful goal timestamp.
    void Transmitted(unsigned index, int32_t goal, bool success, int64_t timestamp) {
        auto& tx = tx_[index];
        if (!success) { tx.valid = false; ClearWindow(); return; }
        if (!tx.valid || tx.goal != goal) {
            tx = {goal, timestamp, true};
            ClearWindow();
        }
    }
    bool Observe(const std::array<Sample, COUNT>& samples, uint8_t mask,
                 int64_t now, int64_t freshness_us) {
        bool changed = mask != mask_;
        for (unsigned i = 0; i < COUNT; ++i) if (mask & (1u << i)) {
            changed |= goals_[i] != samples[i].goal;
            goals_[i] = samples[i].goal;
        }
        mask_ = mask;
        if (changed) ClearWindow();
        if (!mask) { ClearWindow(); return false; }
        bool duplicate = false, restart = !observing_;
        for (unsigned i = 0; i < COUNT; ++i) if (mask & (1u << i)) {
            const auto& s = samples[i];
            const auto& tx = tx_[i];
            if (!s.valid || now < s.timestamp_us || now - s.timestamp_us > freshness_us ||
                !tx.valid || tx.goal != s.goal || s.commanded != s.goal ||
                s.timestamp_us <= tx.time || std::abs(s.goal - s.position) > POSITION_TOLERANCE ||
                std::abs(s.velocity) > SETTLE_VELOCITY_LIMIT) {
                ClearWindow(); return false;
            }
            if (observing_) {
                if (s.timestamp_us < last_[i]) { ClearWindow(); return false; }
                duplicate |= s.timestamp_us == last_[i];
                restart |= s.timestamp_us - last_[i] > freshness_us;
                restart |= std::max(max_[i], s.position) - std::min(min_[i], s.position) > SETTLE_POSITION_DELTA;
            }
        }
        // No wall-clock accumulation and no completion from a reused frame.
        if (duplicate) { if (restart) ClearWindow(); return false; }
        if (restart) ClearWindow();
        bool settled = true;
        for (unsigned i = 0; i < COUNT; ++i) if (mask & (1u << i)) {
            const auto& s = samples[i];
            if (!observing_) {
                start_[i] = s.timestamp_us;
                min_[i] = max_[i] = s.position;
            }
            min_[i] = std::min(min_[i], s.position);
            max_[i] = std::max(max_[i], s.position);
            last_[i] = s.timestamp_us;
            settled &= s.timestamp_us - start_[i] >= SETTLE_DURATION_US;
        }
        observing_ = true;
        count_ = static_cast<uint8_t>(std::min<unsigned>(255, count_ + 1));
        return settled;
    }
    uint8_t Count() const { return count_; }
private:
    struct Tx { int32_t goal = 0; int64_t time = 0; bool valid = false; };
    void ClearWindow() { observing_ = false; count_ = 0; }
    std::array<Tx, COUNT> tx_{};
    std::array<int32_t, COUNT> goals_{}, min_{}, max_{};
    std::array<int64_t, COUNT> start_{}, last_{};
    uint8_t mask_ = 0, count_ = 0;
    bool observing_ = false;
};
}
