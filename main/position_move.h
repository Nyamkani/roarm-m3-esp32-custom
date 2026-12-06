#pragma once
#include <array>
#include <algorithm>
#include <cstdint>
#include <cstdlib>


// Ordinary MOVE only. Does not change HOME/PARK cadence, targets or registers.
#ifndef MOTOR_POSITION_MOVE_OUTPUT_ENABLE
#define MOTOR_POSITION_MOVE_OUTPUT_ENABLE 1
#endif
#ifndef MOTOR_POSITION_STOP_OUTPUT_ENABLE
#define MOTOR_POSITION_STOP_OUTPUT_ENABLE 1
#endif
namespace position_move {
using Goals = std::array<int16_t, 7>;
inline constexpr int SPEED_DEFAULT = 300;
inline constexpr int SPEED_MIN = 10;
inline constexpr int SPEED_MAX = 300;
inline constexpr int64_t PERIOD_US = 10000;
inline constexpr int MAX_INCREMENT = 5;
// MOVE-only trial limits. No PARK goals/admission logic are reused.
inline constexpr int START_COUPLING_LIMIT = 10;
inline constexpr int FEEDBACK_COUPLING_LIMIT = 32;
inline constexpr int TRACKING_LIMIT = 160;
inline bool ValidGoals(const Goals& g) {
    constexpr int low[7]={0,1023,1023,1024,1023,0,700};
    constexpr int high[7]={4095,3071,3071,3071,3071,4095,3396};
    for(unsigned i=0;i<7;++i) if(g[i]<low[i] || g[i]>high[i]) return false;
    return true;
}
enum class Status : uint8_t { IDLE, ACCEPTED, RUNNING, SETTLED, REJECTED, INTERRUPTED, UNKNOWN, STOP_REQUESTED, STOPPING, STOPPED_HOLD, SETTLING };
inline const char* Name(Status s) {
    switch(s) {
    case Status::IDLE: return "IDLE";
    case Status::ACCEPTED: return "ACCEPTED";
    case Status::RUNNING: return "RUNNING";
    case Status::SETTLED: return "SETTLED";
    case Status::REJECTED: return "REJECTED";
    case Status::INTERRUPTED: return "INTERRUPTED";
    case Status::STOP_REQUESTED: return "STOP_REQUESTED";
    case Status::STOPPING: return "STOPPING";
    case Status::SETTLING: return "SETTLING";
    case Status::STOPPED_HOLD: return "STOPPED_HOLD";
    default: return "UNKNOWN";
    }
}
inline bool ValidSpeed(int speed) { return speed >= SPEED_MIN && speed <= SPEED_MAX; }
// Command quantization allowance, NOT a measured mechanical alignment limit.
inline constexpr int RETARGET_QUANTIZATION_LIMIT = 1;
// Bounded measured-pose hold correction; not a mechanical coupling limit.
inline constexpr int SHOULDER_HOLD_CORRECTION = 2;
enum class StartSource { FEEDBACK, COMMANDED_RETARGET };
struct Request { Goals goals{}; uint32_t epoch=0; int speed=SPEED_DEFAULT; };
class Limiter {
public:
    bool Begin(const Goals& start,const Goals& goal,int speed,int64_t now,
               StartSource source=StartSource::FEEDBACK) {
        *this=Limiter{};
        if(!ValidSpeed(speed) || now < 0 || !ValidGoals(start) || !ValidGoals(goal)) return false;
        for(unsigned i=0;i<7;++i) {
            if(start[i]<0 || start[i]>4095 || goal[i]<0 || goal[i]>4095) return false;
            distance_=std::max(distance_,std::abs(int(goal[i])-start[i]));
        }
        const int offset=std::abs(int(start[1])+start[2]-4094);
        const int da=int(goal[1])-start[1], db=int(goal[2])-start[2];
        const bool measured_hold = source == StartSource::FEEDBACK &&
            offset <= START_COUPLING_LIMIT &&
            std::abs(da) <= SHOULDER_HOLD_CORRECTION &&
            std::abs(db) <= SHOULDER_HOLD_CORRECTION;
        if (goal[1]+goal[2]!=4094 || (!measured_hold && int64_t(da)*db>0)) return false;
        if (source == StartSource::COMMANDED_RETARGET) {
            // Only the previous commanded goal may use this quantization rule.
            // No immediate projection: Begin keeps both starting goals intact.
            // A stationary axis is allowed for a one-count rounding correction.
            if (offset > RETARGET_QUANTIZATION_LIMIT) return false;
        } else if (!measured_hold) {
            // Preserve measured-start admission: distribute mechanical offset
            // over substantial opposed travel, never a one-sided alignment.
            if (offset>START_COUPLING_LIMIT || (offset && (int64_t(da)*db>=0 ||
                std::min(std::abs(da),std::abs(db)) < 10*MAX_INCREMENT))) return false;
        }
        hold_correction_=measured_hold;
        start_=current_=start;goal_=goal;speed_=speed;last_us_=now;valid_=true;
        return true;
    }
    bool Advance(int64_t now) {
        if(!valid_ || now<last_us_) return false;
        // Elapsed-time rate limit with fractional accumulation; delayed updates
        // consume at most MAX_INCREMENT counts, with excess time discarded.
        const auto actual_elapsed=now-last_us_;
        const auto previous_progress=progress_;
        const auto elapsed=std::min<int64_t>(actual_elapsed,1000000);
        last_us_=now;
        progress_=std::min(int64_t(distance_)*1000000,progress_+std::min<int64_t>(speed_*elapsed,MAX_INCREMENT*1000000LL));
        if(actual_elapsed>0) {
            command_rate_=double(progress_-previous_progress)/double(actual_elapsed);
            rate_known_=true;
        }
        if(distance_==0) {current_=goal_;return true;}
        // Opposed signed truncation with a shared fraction keeps a retarget
        // pair within its initial +/-1 count envelope and exact at the endpoint.
        // Do not derive one axis by mirroring the other: that would jump at Begin.
        for(unsigned i=0;i<7;++i)
            current_[i]=start_[i]+int64_t(goal_[i]-start_[i])*progress_/(int64_t(distance_)*1000000);
        return true;
    }
    bool StopVelocity(Goals& direction,int& distance,double& rate) const {
        if(!valid_ || !rate_known_) return false;
        for(unsigned i=0;i<7;++i) direction[i]=goal_[i]-start_[i];
        distance=distance_;rate=command_rate_;
        return true;
    }
    // STOP may retain this measured residual, never project either axis.
    bool HasHoldCorrection() const { return hold_correction_; }
    int StopCouplingLimit() const {
        return hold_correction_ ? std::max(1,std::abs(int(start_[1])+start_[2]-4094)) : 1;
    }
    int64_t DurationBudgetUs() const { return (int64_t(distance_)*1000000+speed_-1)/speed_ + 5000000; }
    const Goals& Current() const {return current_;}
    const Goals& Goal() const {return goal_;}
private:
    Goals start_{},goal_{},current_{};
    int distance_=0,speed_=SPEED_DEFAULT;
    int64_t last_us_=0,progress_=0;
    bool valid_=false;
    bool hold_correction_=false;
    bool rate_known_=false;
    double command_rate_=0;
};
}
