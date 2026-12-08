#!/usr/bin/env python3
"""Execute production TX adapter/watchdogs with mocked UART result and clock."""
from pathlib import Path
import re, subprocess, tempfile, sys
sys.dont_write_bytecode = True
from parking_sequence_check import block
root=Path(__file__).resolve().parents[1]
s=(root/'main/motor_interface.cpp').read_text()
h=(root/'main/motor_interface.h').read_text()
tx=block(s,'esp_err_t MotorInterface::SendSyncPosition(')
watch=s[s.index('    const int64_t home_now_us ='):s.index('    if (home_phase_ == HomePhase::PREPARE)',s.index('    const int64_t home_now_us ='))]
park=block(s,'if (esp_timer_get_time() - park_start_us_ > PARK_TIMEOUT_US)')
constants='\n'.join(re.search(r'static constexpr [^;]*\b'+name+r'\b[^;]*;',h).group() for name in (
    'HOME_MAX_TOTAL_US','HOME_MOVE_STAGE_TIMEOUT_US','HOME_PARAMETER_TIMEOUT_US','HOME_SETTLE_TIMEOUT_US','PARK_TIMEOUT_US'))
# Guards against silently changing the protected code while adapting host tests.
assert 'uart_wait_tx_done' in block(s,'esp_err_t MotorInterface::SendRequest(')
assert 'position_settled_ && ValidateFeedback' in block(s,'void MotorInterface::StateParking()')
assert 'position_settled_ && ValidateFeedback' in block(s,'void MotorInterface::StateHoming()')
assert 'EvaluatePositionSettlement(hold_command_, 0x7f)' in s
assert 'HOME_PARK_STEP_COUNTS = 5' in h
harness=r'''
#include "position_settlement.h"
#include "park_stall_compensation.h"
#include "position_tracking.h"
#include <cassert>
#include <cstddef>
#include <iostream>
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
#define pdMS_TO_TICKS(x) (x)
using esp_err_t=int;
constexpr int ESP_OK=0, ESP_ERR_INVALID_ARG=1, ESP_ERR_INVALID_STATE=2;
int64_t clock_us=1000;
int64_t esp_timer_get_time() { return clock_us; }
enum class ST3215Command { SYNC_WRITE };
struct ST3215Request { ST3215Command command; uint8_t address,data_size; const uint8_t* servo_ids;
size_t servo_count; const uint8_t* data; size_t data_len; };
unsigned wire_mask=0;
int wire_goal14=0, wire_goal12=0, wire_goal13=0;
struct ST3215 {
static constexpr size_t MAX_PACKET_SIZE=128;
static int Serialize(const ST3215Request& r,uint8_t*,size_t,size_t& n) {
    assert(r.address==42 && r.data_size==2); wire_mask=0;
    for(size_t j=0;j<r.servo_count;++j) {
        wire_mask|=1u<<(r.servo_ids[j]-11);
        if(r.servo_ids[j]==12) wire_goal12=r.data[2*j]|r.data[2*j+1]<<8;
        if(r.servo_ids[j]==13) wire_goal13=r.data[2*j]|r.data[2*j+1]<<8;
        if(r.servo_ids[j]==14) wire_goal14=r.data[2*j]|r.data[2*j+1]<<8;
    }
    n=20; return ESP_OK;
}
};
enum class MotorInterfaceState { HOMING,PARKING,ARMED };
struct MotorCommandFrame { struct Goal { int target_position=2047; } motors[7]; };
struct MotorInterface {
    park_stall::Compensation park_stall_;
    enum class HomePhase { PREPARE,MOVE_BASE,MOVE_SHOULDER,MOVE_REST,SETTLE_SHOULDER };
    enum class ParkPhase { MOVE };
    static constexpr size_t MOTOR_COUNT=7;
    CONSTANTS
    struct Motor { uint8_t id; uint8_t GetID() { return id; } } motors_[7]={{11},{12},{13},{14},{15},{16},{17}};
    struct Atomic { unsigned load() { return 1; } } home_id13_verified_;
    MotorInterfaceState state_=MotorInterfaceState::HOMING;
    HomePhase home_phase_=HomePhase::MOVE_REST, home_watchdog_phase_=HomePhase::MOVE_REST;
    ParkPhase park_phase_=ParkPhase::MOVE;
    unsigned home_stage_=0,home_watchdog_stage_=0;
    int64_t home_start_us_=0,home_watchdog_start_us_=0,park_start_us_=0;
    tracking::Reason tracking_reason_=tracking::Reason::NONE;
    tracking::Recorder tracking_;
    position_settlement::Observer position_settlement_;
    bool park_first_tx_logged_=false;
    unsigned park_stage_=0;
    bool uart_success=true, hold_possible=true, fault_hold=false, error=false;
    int SendRequest(const uint8_t*,size_t,int) { return uart_success?0:3; }
    bool TryEnterHomeFaultHoldFromSnapshot() { fault_hold=hold_possible; return hold_possible; }
    int timeout_logs=0;void LogParkTimeout() { ++timeout_logs; }
    void EnterError() { error=true; }
    int SendSyncPosition(const MotorCommandFrame& command) TX
    void HomeWatchdog() { WATCH }
    void ParkWatchdog() { if(clock_us-park_start_us_>PARK_TIMEOUT_US) PARK_BLOCK }
};
int main() {
    MotorInterface m; m.tracking_.Start();
    MotorCommandFrame cmd; cmd.motors[3].target_position=2927;
    m.uart_success=false; assert(m.SendSyncPosition(cmd)!=ESP_OK);
    std::array<position_settlement::Sample,7> fb{};
    fb[3]={2927,2927,2927,0,2000,true};
    assert(!m.position_settlement_.Observe(fb,8,2000,30000));
    tracking::Sample record; record.timestamp_us=3000;
    m.tracking_.Append(record,true);
    assert(!m.tracking_.Read().sample.tx_valid);
    m.uart_success=true; clock_us=4000;
    assert(m.SendSyncPosition(cmd)==ESP_OK && wire_goal14==2927);
    record.timestamp_us=5000; record.commanded_goal=2927; m.tracking_.Append(record,true);
    auto sample=m.tracking_.Read().sample;
    assert(sample.tx_valid && sample.last_tx_goal==2927 && sample.tx_timestamp_us==4000);
    for(int t=5000;t<=205000;t+=10000) {
        fb[3].timestamp_us=t;
        assert(m.position_settlement_.Observe(fb,8,t,30000)==(t==205000));
    }
    m.state_=MotorInterfaceState::PARKING;
    cmd.motors[1].target_position=1023; cmd.motors[2].target_position=3071;
    assert(m.SendSyncPosition(cmd)==ESP_OK && (wire_mask&6)==6);
    assert(m.park_first_tx_logged_);
    assert(wire_goal12==1023 && wire_goal13==3071); // same serialized packet
    m.state_=MotorInterfaceState::HOMING; m.home_phase_=MotorInterface::HomePhase::MOVE_SHOULDER;
    assert(m.SendSyncPosition(cmd)==ESP_OK && !(wire_mask&4));
    m.home_phase_=MotorInterface::HomePhase::MOVE_REST;
    clock_us=90000000; m.HomeWatchdog(); assert(!m.fault_hold && !m.error);
    ++clock_us; m.HomeWatchdog(); assert(m.fault_hold && m.tracking_reason_==tracking::Reason::TIMEOUT);
    MotorInterface fail; fail.hold_possible=false; fail.HomeWatchdog(); assert(fail.error);
    MotorInterface park; clock_us=15000000; park.ParkWatchdog(); assert(!park.error);
    ++clock_us; park.ParkWatchdog(); assert(park.timeout_logs==1); assert(park.error && park.tracking_reason_==tracking::Reason::TIMEOUT);
    std::cout << "PASS production SYNC_WRITE/T232 consistency, ID13 exclusion, HOME/PARK watchdogs\n";
}
'''
for key,val in [('CONSTANTS',constants),('TX',tx),('WATCH',watch),('PARK_BLOCK',park)]:
    # Token replacement only: don't replace PARKING or PARK_TIMEOUT_US.
    harness=re.sub(r'\b'+key+r'\b',lambda _:val,harness)
with tempfile.TemporaryDirectory(prefix='settlement-adapter-') as directory:
    cpp=Path(directory)/'test.cpp'; cpp.write_text(harness)
    binary=Path(directory)/'test'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(root/'main'),str(cpp),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
