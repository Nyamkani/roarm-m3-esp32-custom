#!/usr/bin/env python3
"""Execute the production recording adapter with mock feedback/clock, no UART."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'main/motor_interface.cpp').read_text()
adapter = source[source.index('void MotorInterface::RecordPositionTracking('):
                 source.index('void MotorInterface::ChangeState(')]
def block(text, marker):
    start = text.index('{', text.index(marker))
    depth, end = 1, start+1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]
exit_hook = source[source.index('    const bool tracking_exit ='):source.index('    // Publish a separate operation result')]
selector = block(source, 'bool MotorInterface::IsHomeStageServo(')
completion = block(source[source.index('void MotorInterface::CommComplete()'):],
                   'if (state_ == MotorInterfaceState::HOMING && home_command_initialized_)')
harness = r'''
#include "position_tracking.h"
#include "position_settlement.h"
#include <algorithm>
#include <cassert>
#include <iostream>
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
int64_t clock_us = 100000;
int64_t esp_timer_get_time() { return clock_us; }
enum class MotorInterfaceState { HOMING, PARKING, DISARMING, FAULT_HOLD, ERROR, ARMED, DISARMED };
enum class MotorOperation { NONE, PARK, HOME };
enum class MotorOperationStatus { RUNNING, INTERRUPTED, COMPLETED };
struct Feedback { int position=2942, velocity=0, current=42; int64_t timestamp_us=95000; bool valid=true; };
struct Motor { Feedback fb{}; Feedback GetFeedback() { return fb; } };
struct Command { struct Goal { int target_position=2927; } motors[7]; };
struct MotorInterface {
    enum class HomePhase { PREPARE, MOVE_BASE, RELEASE_SHOULDER, MOVE_SHOULDER,
        SETTLE_SHOULDER, SET_SHOULDER_GOAL, VERIFY_SHOULDER_GOAL,
        VERIFY_SHOULDER_POSITION, RESTORE_SHOULDER, MOVE_REST };
    MotorInterfaceState state_ = MotorInterfaceState::HOMING;
    MotorOperation operation_ = MotorOperation::HOME;
    MotorOperationStatus status_=MotorOperationStatus::RUNNING;
    struct Operation { MotorOperation operation; MotorOperationStatus status; };
    Operation GetOperationSnapshot() { return {operation_,status_}; }
    static constexpr int HOME_GOALS[7] = {2043,1703,-1,2927,1549,2048,2046};
    static constexpr int PARK_GOALS[7] = {2047,1023,-1,3030,2047,2047,2047};
    HomePhase home_phase_=HomePhase::MOVE_REST;
    int park_phase_=1, home_stage_=0, park_stage_=4;
    static constexpr size_t MOTOR_COUNT=7;
    struct Frame { Feedback motors[7]; } cycle_feedback_;
    bool home_command_initialized_=true, park_command_initialized_=true;
    using MotorCommandFrame = Command;
    Command home_command_{}, park_command_{}, cycle_command_{};
    position_settlement::Observer position_settlement_;
    bool position_settled_=false, cycle_write_sent_=true;
    static constexpr int64_t FEEDBACK_TIMEOUT_US=30000;
    bool ValidateFeedback(const Frame&,int64_t) { return true; }
    bool EvaluatePositionSettlement(const MotorCommandFrame& goals,uint8_t mask) EVALUATE
    Motor motors_[7];
    uint8_t home_stable_count_=0, park_stable_count_=10, comm_state_=6;
    tracking::Reason tracking_reason_=tracking::Reason::NONE;
    tracking::Recorder tracking_;
    tracking::View GetPositionTracking() { return tracking_.Read(); }
    void RecordPositionTracking(bool force=false, bool terminal=false, bool freeze=false, bool events_only=false);
    bool IsHomeStageServo(size_t index) const SELECTOR
    bool park_stop_pending_=false;
    void TrackExit(MotorInterfaceState next) { EXIT_HOOK }
    void CompleteHome() COMPLETION
};
ADAPTER
int main() {
    MotorInterface normal_home; normal_home.tracking_.Start();
    normal_home.RecordPositionTracking(); normal_home.TrackExit(MotorInterfaceState::ARMED);
    assert(normal_home.GetPositionTracking().completed);
    MotorInterface normal_park; normal_park.state_=MotorInterfaceState::PARKING;
    normal_park.operation_=MotorOperation::PARK; normal_park.tracking_.Start();
    normal_park.RecordPositionTracking(); normal_park.TrackExit(MotorInterfaceState::DISARMING);
    assert(normal_park.GetPositionTracking().recording && !normal_park.GetPositionTracking().completed);
    normal_park.state_=MotorInterfaceState::DISARMING;
    normal_park.TrackExit(MotorInterfaceState::DISARMED);
    assert(normal_park.GetPositionTracking().completed);
    MotorInterface interrupted; interrupted.tracking_.Start();
    interrupted.TrackExit(MotorInterfaceState::DISARMING);
    assert(!interrupted.GetPositionTracking().completed && !interrupted.GetPositionTracking().recording);
    MotorInterface m; m.tracking_.Start();
    m.tracking_.Tx(2927, true, 99000);
    m.RecordPositionTracking();
    auto v=m.GetPositionTracking();
    assert(v.sample.phase==9 && v.sample.stage==0 && v.sample.servo_id==14);
    assert(v.sample.target_error==-15 && v.sample.feedback_timestamp_us==95000);
    assert(v.sample.present_current==42 && v.sample.stable_count==0);
    m.tracking_reason_=tracking::Reason::TIMEOUT;
    ++clock_us; // forced record even before sample interval
    m.RecordPositionTracking(true,true,true);
    m.state_=MotorInterfaceState::FAULT_HOLD;
    m.home_command_.motors[3].target_position=2942;
    m.RecordPositionTracking(true);
    assert(m.GetPositionTracking().sample.commanded_goal==2927);
    assert(m.GetPositionTracking().frozen && m.GetPositionTracking().count==2);
    MotorInterface p; p.state_=MotorInterfaceState::PARKING;
    p.operation_=MotorOperation::PARK; p.tracking_.Start();
    p.park_command_.motors[3].target_position=3030;
    p.RecordPositionTracking();
    assert(p.GetPositionTracking().sample.final_goal==3030);
    assert(p.GetPositionTracking().sample.stage==4);
    assert(p.GetPositionTracking().sample.stable_count==10);
    p.state_=MotorInterfaceState::DISARMING;
    p.park_command_.motors[3].target_position=0;
    clock_us+=200000;
    p.tracking_reason_=tracking::Reason::ERROR_TRANSITION;
    p.RecordPositionTracking(true,true,true);
    v=p.GetPositionTracking();
    assert(v.frozen && v.sample.terminal && v.sample.operation==1);
    assert(v.sample.commanded_goal==3030 && v.sample.feedback_timestamp_us==95000);
    assert(v.sample.feedback_age_us>30000); // never replace old timestamp with now
    MotorInterface missing; missing.tracking_.Start();
    missing.home_command_initialized_=false; missing.motors_[3].fb.valid=false;
    missing.RecordPositionTracking(true,true,true);
    assert(!missing.GetPositionTracking().sample.command_valid);
    assert(!missing.GetPositionTracking().sample.feedback_valid);
    MotorInterface oldpark; oldpark.tracking_.Start();
    oldpark.state_=MotorInterfaceState::DISARMING;
    oldpark.operation_=MotorOperation::PARK; oldpark.status_=MotorOperationStatus::COMPLETED;
    oldpark.RecordPositionTracking(true,true,true);
    assert(!oldpark.GetPositionTracking().found); // unrelated OFF after old PARK
    MotorInterface residual;
    for (int j=0; j<20; ++j) residual.CompleteHome();
    assert(residual.home_stable_count_==0); // observed ID14=2942 is NOT complete
    for (int stage=0; stage<4; ++stage) {
        residual.home_stage_=stage;
        const int i=stage+3;
        residual.cycle_feedback_.motors[i].position=residual.HOME_GOALS[i]+10;
        residual.cycle_feedback_.motors[i].velocity=50;
        residual.position_settlement_.Reset();
        residual.cycle_command_.motors[i].target_position=residual.HOME_GOALS[i];
        residual.position_settlement_.Transmitted(i,residual.HOME_GOALS[i],true,clock_us);
        for (int j=0; j<21; ++j) {
            clock_us+=10000;
            residual.cycle_feedback_.motors[i].timestamp_us=clock_us;
            residual.CompleteHome();
            assert(residual.position_settled_==(j==20));
        }
        assert(residual.home_stable_count_==21);
        residual.cycle_feedback_.motors[i].position=residual.HOME_GOALS[i]+11;
        residual.CompleteHome(); assert(residual.home_stable_count_==0);
        residual.cycle_feedback_.motors[i].position=residual.HOME_GOALS[i]-11;
        residual.CompleteHome(); assert(residual.home_stable_count_==0);
        residual.cycle_feedback_.motors[i].position=residual.HOME_GOALS[i];
        residual.cycle_feedback_.motors[i].velocity=51;
        residual.CompleteHome(); assert(residual.home_stable_count_==0);
    }
    std::cout << "PASS production adapter: HOME/PARK, forced fault, post-hold isolation, "
                 "DISARMING failure, missing/stale feedback\n";
}
'''.replace('ADAPTER', adapter).replace('EXIT_HOOK', exit_hook).replace('SELECTOR', selector).replace('COMPLETION', completion).replace('EVALUATE', block(source, 'bool MotorInterface::EvaluatePositionSettlement('))
with tempfile.TemporaryDirectory(prefix='tracking-integration-') as directory:
    cpp = Path(directory) / 'adapter.cpp'
    cpp.write_text(harness)
    binary = Path(directory) / 'adapter'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I',
                    str(root/'main'), str(cpp), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
