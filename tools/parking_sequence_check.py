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
                       "if (state_ == MotorInterfaceState::PARKING &&")
    # Both production paths must use the same stage selector.
    assert "!IsParkStageServo(i)" in move
    assert "!IsParkStageServo(i)" in completion
    constants = []
    for name in ("PARK_ELBOW_OFFSET", "PARK_GOALS", "PARK_STEP_COUNTS"):
        match = re.search(r"static constexpr [^;]*\b" + name + r"\b[^;]*;", header)
        assert match, name
        constants.append(match.group())
    harness = r'''
#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iostream>
struct MotorInterface {
    static constexpr size_t MOTOR_COUNT = 7;
    CONSTANTS
    struct Motor { int target_position = 0, position = 0, velocity = 0; };
    struct Frame { Motor motors[7]; } park_command_, cycle_feedback_;
    uint8_t park_stage_ = 0, park_stable_count_ = 0;
    int64_t park_last_goal_us_ = 0, now_us = 10000;
    bool IsParkStageServo(size_t index) const SELECTOR
    void Move() MOVE
    void Complete() COMPLETION
};
int main() {
    // Bitmasks of physical servo indices ID11..17; ID13 is never driven.
    const unsigned expected[] = {0x03, 0x08, 0x10, 0x20, 0x40};
    MotorInterface m;
    for (unsigned stage = 0; stage < 5; ++stage) {
        m.park_stage_ = stage;
        for (size_t i = 0; i < 7; ++i) {
            m.park_command_.motors[i].target_position = 0;
            m.cycle_feedback_.motors[i].position = m.PARK_GOALS[i];
            m.cycle_feedback_.motors[i].velocity = 0;
            assert(m.IsParkStageServo(i) == bool(expected[stage] & (1u << i)));
        }
        m.Move();
        for (size_t i = 0; i < 7; ++i) {
            assert(m.park_command_.motors[i].target_position ==
                   ((expected[stage] & (1u << i)) ? m.PARK_STEP_COUNTS : 0));
            // Only a selected joint's position/velocity blocks stage completion.
            m.cycle_feedback_.motors[i].position += 16;
            m.park_stable_count_ = 0;
            m.Complete();
            assert(m.park_stable_count_ == ((expected[stage] & (1u << i)) ? 0 : 1));
            m.cycle_feedback_.motors[i].position -= 16;
            m.cycle_feedback_.motors[i].velocity = 51;
            m.park_stable_count_ = 0;
            m.Complete();
            assert(m.park_stable_count_ == ((expected[stage] & (1u << i)) ? 0 : 1));
            m.cycle_feedback_.motors[i].velocity = 0;
        }
        m.park_stable_count_ = 0;
        for (int sample = 0; sample < 10; ++sample) m.Complete();
        assert(m.park_stable_count_ == 10);
    }
    for (unsigned stage : {5u, 255u}) {
        m.park_stage_ = stage;
        for (size_t i = 0; i < 7; ++i) assert(!m.IsParkStageServo(i));
    }
    std::cout << "PASS: Parking ID11+12 -> ID14 -> ID15 -> ID16 -> ID17; "
                 "production movement/completion loops agree; ID13 excluded\n";
}
'''
    for key, value in (("CONSTANTS", "\n".join(constants)), ("SELECTOR", selector),
                       ("MOVE", move), ("COMPLETION", completion)):
        harness = harness.replace(key, value)
    with tempfile.TemporaryDirectory(prefix="parking-test-") as directory:
        cpp = Path(directory) / "parking.cpp"
        binary = Path(directory) / "parking"
        cpp.write_text(harness)
        subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                        str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
