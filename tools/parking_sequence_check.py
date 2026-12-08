#!/usr/bin/env python3
"""Compile/run actual Parking selector and move/completion loops on the host.

No UART, flashing or motor access. Requires Python 3 and g++.
Run: python3 tools/parking_sequence_check.py
"""
from pathlib import Path
import re
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def block(source: str, marker: str) -> str:
    start = source.index("{", source.index(marker))
    depth = 1
    end = start + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def main() -> None:
    source = (ROOT / "main/motor_interface.cpp").read_text()
    header = (ROOT / "main/motor_interface.h").read_text()
    selector = block(source, "bool MotorInterface::IsParkStageServo(")
    move = block(source, "if (now_us - park_last_goal_us_ >= PARK_GOAL_PERIOD_US)")
    completion = block(source[source.index("void MotorInterface::CommComplete()"):],
                       "if (state_ == MotorInterfaceState::PARKING &&\n        park_phase_ == ParkPhase::MOVE")
    # Both production paths must use the same stage selector.
    assert "!IsParkStageServo(i)" in move
    assert "IsParkStageServo(i)" in completion
    constants = []
    for name in ("PARK_ELBOW_INTERMEDIATE", "PARK_ELBOW_FINAL", "PARK_GOALS", "HOME_GOALS", "HOME_PARK_STEP_COUNTS"):
        match = re.search(r"static constexpr [^;]*\b" + name + r"\b[^;]*;", header)
        assert match, name
        constants.append(match.group())
    harness = r'''
#include "position_settlement.h"
#include "park_stall_compensation.h"
#include "park_shoulder_path.h"
#include "home_safety_config.h"
#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iostream>
int64_t clock_us=10000;
int64_t esp_timer_get_time() { return clock_us; }
struct MotorInterface {
    park_stall::Compensation park_stall_;
    static constexpr size_t MOTOR_COUNT = 7;
    park_shoulder::Path park_shoulder_path_;
    CONSTANTS
    struct Motor { int target_position = 0, position = 0, velocity = 0; int64_t timestamp_us=0; bool valid=true; };
    struct MotorCommandFrame { Motor motors[7]; } park_command_, cycle_feedback_, cycle_command_;
    position_settlement::Observer position_settlement_;
    bool position_settled_=false, cycle_write_sent_=true;
    static constexpr int64_t FEEDBACK_TIMEOUT_US=30000;
    bool ValidateFeedback(const MotorCommandFrame&, int64_t) { return true; }
    bool EvaluatePositionSettlement(const MotorCommandFrame& goals, uint8_t mask) EVALUATE
    uint8_t park_stage_ = 0, park_stable_count_ = 0;
    int64_t park_last_goal_us_ = 0, now_us = 10000;
    int16_t ParkStageGoal(size_t index) const STAGE_GOAL
    bool IsParkStageServo(size_t index) const SELECTOR
    void Move() MOVE
    void Complete() COMPLETION
    enum class HomePhase { MOVE_BASE, MOVE_SHOULDER, MOVE_REST };
    HomePhase home_phase_=HomePhase::MOVE_REST;
    unsigned home_stage_=0;
    MotorCommandFrame home_command_;
    int64_t home_last_goal_us_=0;
    bool error=false;
    bool TryEnterHomeFaultHold(const MotorCommandFrame&) { return false; }
    void EnterError() { error=true; }
    bool IsHomeStageServo(size_t index) const HOME_SELECTOR
    void MoveHome() HOME_MOVE
};
int main() {
    // Bitmasks of physical servo indices ID11..17; ID12/13 are driven together.
    const unsigned expected[] = {0x07, 0x08, 0x10, 0x20, 0x40, 0x08};
    MotorInterface m;
    static_assert(MotorInterface::HOME_PARK_STEP_COUNTS == 5);
    for (unsigned stage = 0; stage < 6; ++stage) {
        m.park_stage_ = stage;
        for (size_t i = 0; i < 7; ++i) {
            m.park_command_.motors[i].target_position = 0;
            m.cycle_feedback_.motors[i].position = m.ParkStageGoal(i);
            m.cycle_feedback_.motors[i].velocity = 0;
            assert(m.IsParkStageServo(i) == bool(expected[stage] & (1u << i)));
        }
        assert(m.park_shoulder_path_.Begin(0,4094,1023,3071,5));
        m.park_command_.motors[2].target_position=4094;
        m.Move();
        for (size_t i = 0; i < 7; ++i) {
            assert(m.park_command_.motors[i].target_position ==
                   (i == 1 ? (stage==0 ? m.park_shoulder_path_.A() : 0) :
                    i == 2 ? (stage==0 ? m.park_shoulder_path_.B() : 4094) :
                   ((expected[stage] & (1u << i)) ? m.HOME_PARK_STEP_COUNTS : 0)));
        }
        m.position_settlement_.Reset();
        for (size_t i=0;i<7;++i) {
            m.cycle_command_.motors[i].target_position=m.ParkStageGoal(i);
            m.position_settlement_.Transmitted(i,m.ParkStageGoal(i),true,clock_us);
        }
        if(stage==1 || stage==5) {
            // A different ID14 goal's successful TX cannot authorize this stage.
            const int wrong=stage==1 ? 3030 : 3055;
            m.position_settlement_.Transmitted(3,wrong,true,clock_us);
            for(int n=0;n<25;++n){
                clock_us+=10000;
                for(auto& fb:m.cycle_feedback_.motors)fb.timestamp_us=clock_us;
                m.Complete();assert(!m.position_settled_);
            }
            m.position_settlement_.Transmitted(3,m.ParkStageGoal(3),true,clock_us);
        }
        for (int sample=0;sample<22;++sample) {
            clock_us+=10000;
            for(auto& fb:m.cycle_feedback_.motors) fb.timestamp_us=clock_us;
            m.Complete();
            assert(m.position_settled_==(sample>=20));
        }
        for(size_t i=0;i<7;++i) {
            m.cycle_feedback_.motors[i].velocity=51;
            clock_us+=10000;
            for(auto& fb:m.cycle_feedback_.motors) fb.timestamp_us=clock_us;
            m.Complete();
            if((stage==4 ? 0x70 : expected[stage]) & (1u<<i)) assert(!m.position_settled_);
            m.cycle_feedback_.motors[i].velocity=0;
            m.cycle_feedback_.motors[i].position+=11;
            clock_us+=10000;
            for(auto& fb:m.cycle_feedback_.motors) fb.timestamp_us=clock_us;
            m.Complete();
            if((stage==4 ? 0x70 : expected[stage]) & (1u<<i)) assert(!m.position_settled_);
            m.cycle_feedback_.motors[i].position-=11;
        }
    }
    // Actual HOME ramp block: +/-5, final remainder, no overshoot, passive ID13 unchanged.
    for(int delta : {-17,-3,3,17}) {
        for(size_t i=0;i<7;++i) m.home_command_.motors[i].target_position=2000;
        m.home_command_.motors[3].target_position=m.HOME_GOALS[3]+delta;
        m.MoveHome();
        assert(!m.error);
        assert(m.home_command_.motors[3].target_position == m.HOME_GOALS[3]+delta-std::clamp(delta,-5,5));
        for(size_t i=0;i<7;++i) if(i!=3) assert(m.home_command_.motors[i].target_position==2000);
    }
    // Initial HOLD, intermediate clearance, then retained HOLD until final stage.
    for(size_t i=0;i<7;++i) m.park_command_.motors[i].target_position=3117;
    m.park_stage_=0; m.Move();
    assert(m.park_command_.motors[3].target_position==3117);
    for(unsigned stage=1;stage<5;++stage) {
        m.park_stage_=stage;
        for(unsigned j=0;j<300;++j) m.Move();
        assert(m.park_command_.motors[3].target_position==3055);
    }
    m.park_stage_=5; m.Move();
    assert(m.park_command_.motors[3].target_position==3050);
    for (unsigned stage : {6u, 255u}) {
        m.park_stage_ = stage;
        for (size_t i = 0; i < 7; ++i) assert(!m.IsParkStageServo(i));
    }
    std::cout << "PASS: Parking ID11+12+13 -> ID14(3055) -> ID15 -> ID16 -> ID17 -> ID14(3030); "
                 "production movement/completion loops agree; ID13 paired\n";
}
'''
    for key, value in (("CONSTANTS", "\n".join(constants)), ("SELECTOR", selector),
                       ("STAGE_GOAL", block(source, "int16_t MotorInterface::ParkStageGoal(")), ("MOVE", move), ("COMPLETION", completion),
                       ("HOME_SELECTOR", block(source, "bool MotorInterface::IsHomeStageServo(")),
                       ("HOME_MOVE", block(source, "if (moving && now_us - home_last_goal_us_ >= PARK_GOAL_PERIOD_US)")),
                       ("EVALUATE", block(source, "bool MotorInterface::EvaluatePositionSettlement("))):
        harness = re.sub(r'\b' + key + r'\b', lambda _: value, harness)
    with tempfile.TemporaryDirectory(prefix="parking-test-") as directory:
        cpp = Path(directory) / "parking.cpp"
        binary = Path(directory) / "parking"
        cpp.write_text(harness)
        subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT/"main"), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
