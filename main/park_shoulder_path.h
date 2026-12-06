#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include "position_settlement.h"

namespace park_shoulder {
// Trial admission envelope: observed +9 plus 3 counts margin. Not the
// independent 64-count runtime fault envelope, nor the ramp increment.
inline constexpr int32_t INITIAL_COUPLING_TOLERANCE = 12;
class Path {
public:
    bool Begin(int32_t a, int32_t b, int32_t goal_a, int32_t goal_b, int32_t step) {
        *this = Path{};
        if (a < 0 || a > 4095 || b < 0 || b > 4095 ||
            goal_a < 0 || goal_a > 4095 || goal_b < 0 || goal_b > 4095 ||
            goal_a + goal_b != 4094 || step <= 0) return false;
        const int32_t error = std::abs(a + b - 4094);
        const int32_t da = goal_a - a, db = goal_b - b;
        if (error > INITIAL_COUPLING_TOLERANCE) return false;
        // Geometric near-target exception only. Callers must verify fresh,
        // stationary feedback and torque before beginning/reseeding the path.
        // Do not declare completion here: final TX + 200ms settlement still apply.
        const bool near_target = std::abs(da) <= position_settlement::POSITION_TOLERANCE &&
                                 std::abs(db) <= position_settlement::POSITION_TOLERANCE;
        // Outside that small envelope retain the original opposed-direction and
        // minimum-travel guards. The initial coupling limit above is never waived.
        if (!near_target && (int64_t(da) * db > 0 ||
            (error && (int64_t(da) * db >= 0 ||
             std::min(std::abs(da), std::abs(db)) < 2 * error)))) return false;
        a_ = a; b_ = b; da_ = da; db_ = db;
        steps_ = std::max<int32_t>(1, (std::max(std::abs(da), std::abs(db)) + step - 1) / step);
        valid_ = true;
        return true;
    }
    void Advance() { if (valid_ && tick_ < steps_) ++tick_; }
    int32_t A() const { return a_ + int64_t(da_) * tick_ / steps_; }
    int32_t B() const { return b_ + int64_t(db_) * tick_ / steps_; }
private:
    int32_t a_=0,b_=0,da_=0,db_=0,steps_=1,tick_=0;
    bool valid_=false;
};
}
