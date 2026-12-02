// Host-only lifecycle/format fixture. No ESP-IDF or UART.
#include "position_tracking.h"
#include <cassert>
#include <iostream>
using namespace tracking;
void dump(const Recorder& r, RecordType type, uint32_t run = 0) {
    auto v = r.Read(0, type, run);
    char json[2048];
    for (uint32_t seq=v.oldest_seq; seq<=v.newest_seq && v.count; ++seq) {
        assert(Format(r.Read(seq,type,run),json,sizeof(json)));
        std::cout << json << '\n';
    }
}
int main() {
    Recorder r; r.Start(true);
    Sample s{}; s.operation=2; s.final_goal=2927; s.commanded_goal=3000;
    s.command_valid=s.feedback_valid=true; s.present_position=2942;
    // Full maximum HOME interval, including phase/stage and goal-reached events.
    for (int i=0; i<=24000; ++i) {
        s.timestamp_us=1000000LL+i*20000LL;
        s.feedback_timestamp_us=s.timestamp_us-5000;
        s.phase=static_cast<uint8_t>(i/2401); s.stage=(i/1000)%4;
        if (i==500) s.commanded_goal=2927;
        r.Tx(s.commanded_goal,true,s.timestamp_us-1000);
        r.Append(s);
    }
    s.terminal=true; r.Append(s,true);
    auto home=r.Read(); auto longitudinal=r.Read(0,RecordType::LONG_TERM);
    assert(home.completed && !home.recording && !home.frozen && home.overwritten>0);
    assert(home.end_us-home.start_us==480000000);
    assert(longitudinal.count<Recorder::LONG_CAPACITY && !longitudinal.truncated);
    assert(r.Read(longitudinal.oldest_seq,RecordType::LONG_TERM).sample.event_flags&1);
    bool phase=false, goal=false;
    for (uint32_t seq=longitudinal.oldest_seq; seq<=longitudinal.newest_seq; ++seq) {
        const auto v=r.Read(seq,RecordType::LONG_TERM);
        phase |= (v.sample.event_flags&2)!=0; goal |= (v.sample.event_flags&4)!=0;
    }
    assert(phase && goal && (longitudinal.sample.event_flags&16));
    dump(r,RecordType::DETAILED); dump(r,RecordType::LONG_TERM);
    // Normal PARK must remain recording until the adapter signals verified end.
    r.Start(true); s={}; s.operation=1; s.final_goal=3024; s.commanded_goal=3024;
    s.command_valid=s.feedback_valid=true; s.present_position=3024;
    s.timestamp_us=500000000; s.feedback_timestamp_us=s.timestamp_us; r.Append(s);
    s.timestamp_us+=15000000; s.feedback_timestamp_us=s.timestamp_us; r.Append(s,true);
    assert(r.Read().recording && !r.Read().completed);
    s.terminal=true; s.timestamp_us+=1000; r.Append(s,true);
    assert(r.Read().completed && r.Read().run==2);
    dump(r,RecordType::DETAILED); dump(r,RecordType::LONG_TERM);
    // Fault snapshot remains immutable when later Hold goals/TX differ.
    r.Start(true); s.terminal=false; s.operation=2; s.phase=9; s.stage=0;
    s.final_goal=s.commanded_goal=2927; s.present_position=2942;
    s.timestamp_us=600000000; s.feedback_timestamp_us=s.timestamp_us; r.Tx(2927,true,s.timestamp_us); r.Append(s);
    s.timestamp_us+=90000000; s.terminal=true; s.reason=Reason::TIMEOUT; r.Append(s,true,true);
    const auto fault=r.Read(); assert(fault.frozen && !fault.completed && !fault.recording);
    s.commanded_goal=2942; r.Tx(2942,true,s.timestamp_us+1); r.Append(s,true);
    assert(r.Read().sample.commanded_goal==2927);
    dump(r,RecordType::DETAILED); dump(r,RecordType::LONG_TERM);
    // Keep fault bank while several normal runs reuse the other bank (O(1)).
    for(int i=0;i<3;++i) {
        r.Start(true); s.reason=Reason::NONE; s.terminal=true; r.Append(s,true);
        assert(r.Read(0,RecordType::DETAILED,fault.run).frozen);
        assert(r.Read().run==uint32_t(4+i));
    }
    // Bounded event storm: retain beginning, reserve terminal slot, report loss.
    r.Start(true); s.terminal=false;
    for(int i=0;i<400;++i) { s.phase=i%10; s.timestamp_us+=1000; r.Append(s); }
    s.terminal=true; s.reason=Reason::TIMEOUT; r.Append(s,true,true);
    const auto overflow=r.Read(0,RecordType::LONG_TERM);
    assert(overflow.count==256 && overflow.truncated && overflow.dropped>0);
    assert(overflow.sample.terminal && overflow.sample.reason==Reason::TIMEOUT);
    dump(r,RecordType::LONG_TERM);
    // Two faults consume both banks; next start explicitly reports oldest eviction.
    r.Start(true); assert(r.Read().evicted_run==fault.run);
    assert(!r.Read(0,RecordType::DETAILED,fault.run).found);
    std::cerr << "PASS: HOME 480s, PARK completion, phase/goal events, freeze, two banks, overflow, run IDs; recorder=" << sizeof(r) << " bytes\n";
}
