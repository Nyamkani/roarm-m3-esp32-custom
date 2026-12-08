#pragma once
#include "position_settlement.h"

// Experimental ID14 Stage-1 clearance corridor. Encoder limits are not a
// mechanical clearance proof. Enable only after verifying BOTH directions
// target +/- OFFSET at this PARK posture whenever the target changes.
// Does not alter HOME development limits; raw limits are checked separately.
#ifndef MOTOR_PARK_STALL_COMPENSATION_RANGE_VERIFIED
#define MOTOR_PARK_STALL_COMPENSATION_RANGE_VERIFIED 1
#endif
namespace park_stall {
inline constexpr int OFFSET=5;
inline constexpr int64_t DETECT_US=500000, RESPONSE_US=1000000, FRESH_US=30000;
enum class Event { NONE, BLOCKED, BOOST, RESTORE, FAILED };
class Compensation {
public:
    void Reset() { *this=Compensation{}; }
    bool Active() const { return used_ && !failed_; }
    int Goal(int target) const { return boosting_ ? boost_goal_ : target; }
    const char* Reason() const { return reason_; }
    // Read-only event diagnostics; failure retains the phase that failed.
    bool Used() const { return used_; }
    int BoostGoal() const { return boost_goal_; } // Meaningful only when Used().
    const char* Phase() const {
        return used_ ? (boosting_ ? "BOOST" : "RESTORE_SETTLE") :
                       (window_ ? "DETECT" : "IDLE");
    }
    int64_t PhaseElapsedUs(int64_t now) const {
        const int64_t start = used_ ? (boosting_ ? started_ : restored_) : since_;
        return (used_ || window_) && now >= start ? now - start : 0;
    }
    void Transmitted(int goal, bool success, int64_t time) {
        if (!success) { tx_valid_=false; return; }
        if (!tx_valid_ || tx_goal_!=goal) { tx_time_=time; tx_goal_=goal; }
        tx_valid_=true;
    }
    Event Update(int target, int commanded, int position, int velocity, int64_t stamp,
                 int64_t now, bool valid, bool corridor_verified) {
        if (failed_) return Event::FAILED;
        if (target<0 || target>4095) return Fail("INVALID_TARGET");
        if (target!=target_) {
            if (used_) return Fail("TARGET_CHANGED"); // never rearm a spent attempt
            target_=target;window_=false;
        }
        const int error=std::abs(position-target);
        const bool safe=valid && stamp>0 && stamp<=now && now-stamp<=FRESH_US &&
            position>=0 && position<=4095 && std::abs(commanded-position)<=160;
        if (!safe) { window_=false; return used_ ? Fail("INVALID_FEEDBACK_OR_TRACKING") : Event::NONE; }
        if (used_) {
            // Motion uses the existing PARK guards, not the stationary-speed
            // threshold. The common Observer still requires <=50 for settling.
            // This does not establish a mechanically validated motion-speed cap.
            if (!corridor_verified) return Fail("UNVERIFIED_CORRIDOR");
            if (error>best_error_+position_settlement::SETTLE_POSITION_DELTA)
                return Fail("POSITION_ERROR_WORSENED");
            best_error_=std::min(best_error_,error);
            if (now-started_>=RESPONSE_US && boosting_) return Fail("COMPENSATION_TIMEOUT");
            if (!boosting_ && now-restored_>=RESPONSE_US && error>position_settlement::POSITION_TOLERANCE)
                return Fail("RESTORE_NOT_REACHED");
            if (!tx_valid_) return Fail("TX_FAILED");
            if (stamp<=last_) return Event::NONE;
            last_=stamp;
            if (boosting_ && tx_goal_==boost_goal_ && stamp>tx_time_ &&
                error<=position_settlement::POSITION_TOLERANCE) {
                boosting_=false; restored_=now; return Event::RESTORE;
            }
            return Event::NONE;
        }
        if (commanded!=target || !tx_valid_ || tx_goal_!=target || stamp<=tx_time_ ||
            error<=position_settlement::POSITION_TOLERANCE ||
            std::abs(velocity)>position_settlement::SETTLE_VELOCITY_LIMIT) {
            window_=false; return Event::NONE;
        }
        if (stamp<=last_) return Event::NONE;
        if (!window_ || stamp-last_>FRESH_US ||
            std::max(high_,position)-std::min(low_,position)>position_settlement::SETTLE_POSITION_DELTA) {
            since_=stamp;low_=high_=position;window_=true;
        }
        last_=stamp;low_=std::min(low_,position);high_=std::max(high_,position);
        if (stamp-since_<DETECT_US) return Event::NONE;
        if (!corridor_verified) {
            if (blocked_) return Event::NONE;
            blocked_=true;return Event::BLOCKED;
        }
        const int32_t signed_error=target-position;
        boost_goal_=target+(signed_error>0 ? OFFSET : -OFFSET);
        if (boost_goal_<0 || boost_goal_>4095) return Fail("CORRIDOR_LIMIT");
        used_=boosting_=true;best_error_=error;started_=now;
        return Event::BOOST;
    }
private:
    Event Fail(const char* why) {failed_=true;reason_=why;return Event::FAILED;}
    bool window_=false,used_=false,boosting_=false,failed_=false,blocked_=false,tx_valid_=false;
    int target_=-1,boost_goal_=0,best_error_=0,low_=0,high_=0,tx_goal_=0;
    int64_t since_=0,last_=0,started_=0,restored_=0,tx_time_=0;
    const char* reason_="NONE";
};
}
