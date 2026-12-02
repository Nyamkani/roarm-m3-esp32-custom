#include "position_settlement.h"
#include <cassert>
#include <iostream>
using namespace position_settlement;
int main() {
    Observer o;
    std::array<Sample,7> s{};
    auto sample = [&](int64_t t, int position=2927, int velocity=0) {
        s[3] = {2927,2927,position,velocity,t,true};
        return o.Observe(s,8,t+100,30000);
    };
    // Tolerance before final UART success is insufficient.
    for(int t=10000;t<=300000;t+=10000) assert(!sample(t,2920));
    o.Transmitted(3,2924,true,300000);
    for(int t=310000;t<=600000;t+=10000) assert(!sample(t,2920));
    o.Transmitted(3,2927,false,600000);
    assert(!sample(610000));
    o.Transmitted(3,2927,true,620000);
    assert(!sample(619000)); // feedback predates final UART completion
    for(int t=630000;t<830000;t+=10000) {
        o.Transmitted(3,2927,true,t+1000); // repeated write does not postpone settlement
        assert(!sample(t));
    }
    assert(sample(830000));
    assert(!sample(830000)); // repeated frame cannot re-authorize completion
    assert(!o.Observe(s,8,1000000,30000)); // stale feedback
    // No skipped interval counts toward continuous stability.
    assert(!sample(1100000)); assert(!sample(1400000));
    // Drifting across >2 counts resets the entire observation window.
    assert(!sample(1410000,2928)); assert(!sample(1420000,2930));
    for(int t=1430000;t<1620000;t+=10000) assert(!sample(t,2930));
    assert(sample(1620000,2930));
    assert(!sample(1630000,2930,51));
    // Stationary but outside tolerance is not complete (observed ID14 +15).
    for(int t=1640000;t<=2000000;t+=10000) assert(!sample(t,2942));
    // Continuous goal updates invalidate settled window, even if feedback follows.
    for(int t=2010000;t<2300000;t+=10000) {
        int goal=2927+(t-2010000)/10000;
        o.Transmitted(3,goal,true,t-1000);
        s[3]={goal,goal,goal,0,t,true};
        assert(!o.Observe(s,8,t,30000));
    }
    // Two-servo stage: both final TX + distinct samples + duration required.
    o.Reset();
    o.Transmitted(0,2047,true,1000);
    for(int t=10000;t<=300000;t+=10000) {
        s[0]={2047,2047,2047,0,t,true}; s[1]={1023,1023,1023,0,t,true};
        assert(!o.Observe(s,3,t,30000));
    }
    o.Transmitted(1,1023,true,300000);
    for(int t=310000;t<=510000;t+=10000) {
        s[0].timestamp_us=s[1].timestamp_us=t;
        assert(o.Observe(s,3,t,30000)==(t==510000));
    }
    o.Reset(); // same goal in a later stage/run must be transmitted anew
    assert(!o.Observe(s,3,510000,30000));
    // Ordinary fixed position command: all seven joints share this same policy.
    o.Reset();
    for(unsigned i=0;i<7;++i) o.Transmitted(i,2047,true,1000);
    for(int t=10000;t<=210000;t+=10000) {
        for(auto& v:s) v={2047,2047,2047,0,t,true};
        assert(o.Observe(s,0x7f,t,30000)==(t==210000));
    }
    s[6].commanded=2046; // final TX history alone does not authorize changed command
    for(auto& v:s) v.timestamp_us=220000;
    assert(!o.Observe(s,0x7f,220000,30000) && o.Count()==0);
    s[6].commanded=2047; s[6].valid=false;
    assert(!o.Observe(s,0x7f,220000,30000));
    std::cout << "PASS position settlement: final TX, timestamps, 200ms window, delta, stall, goal reset, paired stage\n";
}
