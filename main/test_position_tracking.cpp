#include "position_tracking.h"
#include <cassert>
#include <iostream>
#include <chrono>
#include <limits>

int main() {
    tracking::Recorder r;
    assert(!r.Read().found);
    assert(r.Start());
    tracking::Sample s{};
    s.timestamp_us = 100000; s.operation = 2; s.phase = 9;
    s.final_goal = 2927; s.commanded_goal = 2930;
    s.command_valid = s.feedback_valid = true;
    s.present_position = 2942; s.present_velocity = 0; s.present_current = -42;
    s.feedback_timestamp_us = 95000;
    r.Tx(2933, true, 96000); r.Append(s);
    auto v = r.Read();
    assert(v.sample.target_error == -15 && v.sample.tracking_error == -12);
    assert(v.sample.feedback_timestamp_us == 95000 && v.sample.feedback_age_us == 5000);
    assert(v.sample.last_tx_goal == 2933 && v.sample.tx_timestamp_us == 96000);
    r.Append(s); assert(r.Read().count == 1); // rate limit
    r.Tx(2927, false, 110000);
    s.timestamp_us += 20000; s.present_position = 2920;
    r.Append(s); v = r.Read();
    assert(v.sample.target_error == 7 && v.sample.tracking_error == 10);
    assert(v.sample.last_tx_goal == 2933 && v.sample.tx_timestamp_us == 96000);
    assert(v.sample.tx_status == tracking::TxStatus::FAILED && v.sample.tx_valid);
    for (unsigned i = 0; i < 200; ++i) {
        s.timestamp_us += 20000; r.Append(s);
    }
    v = r.Read(); assert(v.count == 128);
    assert(!r.Read(v.oldest_seq-1).found && !r.Read(v.newest_seq+1).found);
    for (uint32_t seq = v.oldest_seq; seq <= v.newest_seq; ++seq)
        assert(r.Read(seq).sample.seq == seq);
    // Forced fault sample bypasses rate limit and retains HOME goals, not hold.
    s.terminal = true; s.reason = tracking::Reason::TIMEOUT;
    s.commanded_goal = 2927; s.present_position = 2942;
    r.Append(s, true, true); const auto fault = r.Read();
    s.commanded_goal = 2942; s.operation = 0;
    r.Tx(2942, true, 9999999); r.Append(s, true);
    assert(!r.Start()); // no silent loss after recovery or another operation
    assert(r.Read().sample.seq == fault.sample.seq);
    assert(r.Read().sample.commanded_goal == 2927 && r.Read().frozen);
    char output[1536]; assert(tracking::Format(r.Read(), output, sizeof(output)));
    std::cout << output << '\n';
    char tiny[8]; assert(!tracking::Format(r.Read(), tiny, sizeof(tiny)));
    tracking::Recorder incomplete;
    incomplete.Start(); incomplete.Tx(2927, false, 1);
    incomplete.Append({}, true);
    assert(!incomplete.Read().sample.tx_valid);
    assert(!incomplete.Read().sample.feedback_valid);
    assert(incomplete.Read().sample.feedback_age_us == -1);
    assert(tracking::Format(incomplete.Read(999), output, sizeof(output)));
    std::cout << output << '\n';
    // Successful runs may restart, sequences remain distinct across runs.
    const auto old = incomplete.Read().sample.seq;
    assert(incomplete.Start()); incomplete.Append({}, true);
    assert(incomplete.Read().sample.seq > old && !incomplete.Read(old).found);
    // Conservative maximal-width JSON formatting.
    auto wide = fault;
    wide.sample.timestamp_us = wide.sample.tx_timestamp_us = INT64_MAX;
    wide.sample.feedback_timestamp_us = wide.sample.feedback_age_us = INT64_MAX;
    wide.sample.final_goal = wide.sample.commanded_goal = wide.sample.last_tx_goal = INT32_MIN;
    wide.sample.present_position = wide.sample.present_velocity = wide.sample.present_current = INT32_MIN;
    wide.sample.target_error = wide.sample.tracking_error = INT32_MIN;
    assert(tracking::Format(wide, output, sizeof(output)));
    tracking::Recorder bench; bench.Start(); s.terminal=false; s.reason=tracking::Reason::NONE;
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < 100000; ++i) { s.timestamp_us = i*20000LL; bench.Append(s); }
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now()-begin).count();
    std::cerr << "PASS tracking: sample=" << sizeof(s) << " recorder=" << sizeof(r)
              << " bytes; host append average=" << ns/100000 << " ns (not ESP32 WCET); "
              << "last=" << bench.Read().sample.seq << '\n';
}
