# Initialization / MOVE interlock — phase 1

> **Documentation scope — v0.2.3 (2026-12-02):** Initialization/calibration interlock is still fail-closed for ordinary MOVE. Separately gated HOME/PARK execution has been tested physically; descriptions below claiming HOME is universally disabled are from earlier project phases. For currently applicable commands and limits, use [CURRENT_FIRMWARE_COMMANDS.md](CURRENT_FIRMWARE_COMMANDS.md) and [documentation index](README.md). Historical sections below are retained for traceability.

Status: implemented in source; build and hardware smoke test of this change are pending.

## Approved architecture

An SBC-KCF request may initiate supervised initialization later. The ESP32 independently decides whether a MOVE is permitted.
Ordinary ARM must not trigger HOME or calibration. Boot must not start physical motion.
The intended path is: read-only boot diagnostics -> authorized HOME -> verified mechanical calibration -> PARK (where safe) -> DISARMED and initialized -> ordinary ARM -> MOVE.

## Implemented

- MotorInterface has a fail-closed initialization_complete flag, initially false.
- CanExecuteMove() requires both ARMED and initialization complete.
- JSON T=102 and T=1041 are rejected if CanExecuteMove() is false.
- Read-only T=211 includes initialization_complete and move_allowed.
- No function currently sets initialized true: calibration and the initialization coordinator are not implemented.
- Existing ARM/PARK/bench HOME gates remain independent; POSITION mode still rejects general motion commands.
- HOME execution remains disabled by default; no EEPROM calibration writes.

## Tests

Build: bash tools/home_build_check.sh
After flashing the latest firmware, when the robot is not moving:
python3 tools/init_readonly_smoke.py --port /dev/ttyUSB0 --expect-state DISARMED
Or with an already safely ARMED robot: change expect-state to ARMED.
Expected: initialization_complete=false, move_allowed=false, PASS.
The script sends T=211 only. Opening serial can reset some ESP32 boards.
The status check alone cannot prove the physical command paths are blocked; further integration tests are required.

## Future

Implement real calibration reference validation and initialization authorization; define persistence, invalidation, emergency behavior and recovery before enabling MOVE.
Never treat HOME/COMPLETED or PARK/COMPLETED alone as proof of calibration validity.

## Phase 2 protocol skeleton (still not executable)

- T=218,cmd=1: explicit future SBC-KCF initialize request; currently always returns motor_unavailable and performs no motor writes.
- T=219: read-only initialization status: initialization_status=NOT_INITIALIZED, initialization_complete=false, calibration_valid=false, move_allowed=false, execution_enabled=false.
- T=211 additionally reports calibration_valid=false.
- No coordinator, automatic HOME, actual calibration procedure, offset storage or readiness grant has been implemented.

After building/flashing the latest firmware, with a stationary robot:
python3 tools/init_protocol_smoke.py --port /dev/ttyUSB0 --expect-state DISARMED
Optional T218 rejection check only after T219 reports execution_enabled=false:
python3 tools/init_protocol_smoke.py --port /dev/ttyUSB0 --expect-state DISARMED --check-rejection

Only T211 and T219 are sent by default. T218 check is opt-in and must never be run with firmware that supports actual initialization execution.
## Calibration data model — read-only groundwork

- `main/calibration_data.h`: schema version 1, seven ST3215 servo references (IDs 11..17), raw zero, sign, raw limits, and ID12/ID13 pair reference.
- `IsStructurallyValid()` checks field ranges and pair consistency; it does not establish physical validity. Independent mechanical reference confirmation is required.
- All stored values are initially unknown and the firmware cannot mark calibration valid.
- `T=220` reports schema version 1, calibration_valid=false, record_verified=false, persisted=false, seven null references for zero, direction and raw limits, and shoulder_pair_sum_raw=null.
- No physical movement, offset calibration writes, NVS persistence, or change to HOME/PARK targets has been added.
- Read-only Python smoke (after flashing this build): `python3 tools/calibration_readonly_smoke.py --port /dev/ttyUSB0 --expect-state DISARMED`. Sends only T211, T219, T220.
- Compilation and on-device verification for these new changes remain pending until locally tested.

## Raw encoder diagnostics — T=221

`{"T":221}` reads the most recent complete seven-servo feedback snapshot,
without creating a new ST3215 UART transaction. It returns servo IDs
11..17, their raw encoder positions, signed raw velocities and the age in
microseconds of the oldest sample. If snapshot acquisition, freshness or
position bounds checks fail, it returns `raw_feedback_unavailable`.
The values are **raw servo counts, not calibrated mechanical joint angles**.
A fresh raw position is not proof of correct home or mechanical zero.

After a VS Code ESP-IDF build and flash, with stationary arm:
`python3 tools/raw_encoder_readonly_smoke.py --port /dev/ttyUSB0 --expect-state DISARMED`

The smoke script sends only T211/T221. No new calibration write path, NVS,
servo EEPROM modification, HOME execution or MOVE permission is added.
Build and hardware verification of these changes are pending user test.
