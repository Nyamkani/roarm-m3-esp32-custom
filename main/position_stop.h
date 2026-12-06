#pragma once
#include "position_move.h"
#include <cmath>

namespace position_move {
// Software trial value, not a mechanically validated braking acceleration.
inline constexpr double STOP_DECELERATION_COUNTS_S2=300.0;
class DecelerationLimiter {
public:
    bool Begin(const Limiter& move, const Goals& commanded, int64_t now) {
        *this=DecelerationLimiter{};
        if(now<0) return Fail("STOP_CLOCK_ERROR");
        if(commanded!=move.Current() || !ValidGoals(commanded)) return Fail("STOP_INVALID_COMMAND");
        if(!move.StopVelocity(direction_,distance_,velocity_) ||
           !std::isfinite(velocity_) || velocity_<0 || velocity_>SPEED_MAX)
            return Fail("STOP_RATE_UNAVAILABLE");
        start_=current_=commanded;
        const int pair=start_[1]+start_[2]-4094;
        coupling_limit_=move.StopCouplingLimit();
        if(std::abs(pair)>coupling_limit_ || (!move.HasHoldCorrection() && int64_t(direction_[1])*direction_[2]>0)) return Fail("STOP_COMMAND_COUPLING");
        planned_distance_=velocity_*velocity_/(2*STOP_DECELERATION_COUNTS_S2);
        if(distance_==0 && velocity_!=0) return Fail("STOP_RATE_UNAVAILABLE");
        // Check continuous endpoint as well as integer goals. Never clip a stop
        // to a joint limit. Every intermediate coordinate is monotone.
        constexpr int low[7]={0,1023,1023,1024,1023,0,700};
        constexpr int high[7]={4095,3071,3071,3071,3071,4095,3396};
        for(unsigned i=0;i<7;++i) {
            const double end=start_[i]+Ratio(i)*planned_distance_;
            if(end<low[i] || end>high[i]) return Fail("STOP_INSUFFICIENT_RANGE");
        }
        const double end_pair=pair+(Ratio(1)+Ratio(2))*planned_distance_;
        // Check the continuous coupling endpoint, then every integer output.
        // Only a measured hold-correction path may retain its original residual.
        if(end_pair < -double(coupling_limit_) || end_pair > double(coupling_limit_)) return Fail("STOP_COMMAND_COUPLING");
        last_us_=now;valid_=true;
        return true;
    }
    bool Advance(int64_t now) {
        if(!valid_) return false;
        if(now<last_us_) return Fail("STOP_CLOCK_ERROR");
        const double dt=double(now-last_us_)/1000000.0;
        last_us_=now;
        const double time_to_zero=velocity_/STOP_DECELERATION_COUNTS_S2;
        const double used=std::min(dt,time_to_zero);
        const double step=std::min(double(MAX_INCREMENT),
            std::max(0.0,velocity_*used-0.5*STOP_DECELERATION_COUNTS_S2*used*used));
        displacement_+=step; // Fractional counts retained; excess delayed travel discarded.
        velocity_=dt>=time_to_zero ? 0.0 : std::max(0.0,velocity_-STOP_DECELERATION_COUNTS_S2*used);
        Goals next=current_;
        for(unsigned i=0;i<7;++i) {
            next[i]=start_[i]+static_cast<int>(Ratio(i)*displacement_);
            if(std::abs(int(next[i])-current_[i])>MAX_INCREMENT) return Fail("STOP_INCREMENT_ERROR");
        }
        if(!ValidGoals(next)) return Fail("STOP_INVALID_COMMAND");
        if(std::abs(next[1]+next[2]-4094)>coupling_limit_) return Fail("STOP_COMMAND_COUPLING");
        current_=next;return true;
    }
    const char* Error() const {return error_;}
    bool Finished() const {return valid_ && velocity_==0;}
    const Goals& Current() const {return current_;}
    double Velocity() const {return velocity_;}
    double PlannedDistance() const {return planned_distance_;}
private:
    bool Fail(const char* reason) {error_=reason;valid_=false;return false;}
    const char* error_="NONE";
    double Ratio(unsigned i) const {return distance_ ? double(direction_[i])/distance_ : 0;}
    Goals start_{},current_{},direction_{};
    int distance_=0;
    int coupling_limit_=1;
    int64_t last_us_=0;
    double velocity_=0,displacement_=0,planned_distance_=0;
    bool valid_=false;
};
}
