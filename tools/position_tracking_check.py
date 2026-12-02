#!/usr/bin/env python3
"""Host tests only. Does not open serial ports or execute firmware."""
import json
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="tracking-check-") as d:
    binary = Path(d) / "tracking"
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I", str(root / "main"), str(root / "main/test_position_tracking.cpp"),
                    "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
    records = [json.loads(line) for line in result.stdout.splitlines()]
    assert records[0]["T"] == 232 and records[0]["frozen"]
    sample = records[0]["sample"]
    assert sample["commanded_goal"] == 2927 and sample["present_position"] == 2942
    assert sample["servo_goal_readback"] is None and sample["tx_status"] == 2
    assert records[1]["sample"] is None and not records[1]["ok"]
    print(result.stderr.strip())

main = (root / "main/main.cpp").read_text()
motor = (root / "main/motor_interface.cpp").read_text()
arm = (root / "main/arm_command_interface.cpp").read_text()
assert len(re.findall(r"type->valuedouble == 232\.0", main)) == 1
assert not re.search(r"\b232\b", arm)
handler = main[main.index("// T232:"):main.index("// T=211:")]
assert "GetPositionTracking(seq," in handler and "tracking::Format" in handler
assert "SendRequest" not in handler and "parameter_fsm_" not in handler
complete = motor[motor.index("void MotorInterface::CommComplete()"):motor.index("void MotorInterface::RecordCommunicationError()")]
assert complete.index("home_stable_count_ = position_settlement_.Count()") < complete.index("RecordPositionTracking();")
change = motor[motor.index("void MotorInterface::ChangeState("):motor.index("void MotorInterface::EnterState(")]
assert change.index("RecordPositionTracking(true") < change.index("ExitState(state_)")
send = motor[motor.index("esp_err_t MotorInterface::SendSyncPosition("):motor.index("void MotorInterface::CommSyncWrite()")]
assert send.index("const esp_err_t sent = SendRequest") < send.index("tracking_.Tx(")
print("PASS: bounded JSON, missing sample, T232 routing/collision and production hook ordering")
