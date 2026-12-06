# PARK shoulder re-entry diagnostics

The prior geometric path guard rejected a nonzero coupling offset when either
servo had zero remaining travel (including ID12=1021 / ID13=3071).

A bounded near-target exception now precedes ordinary direction/minimum-travel
checks: each shoulder must be within the shared position tolerance (10 counts)
and the existing initial coupling tolerance (12 counts). Raw range and symmetric
final-goal validation remain mandatory. Outside this envelope the original path
checks are unchanged. The exception is geometric only: both production admission
sites check fresh valid feedback, physical range and velocity <=50 raw before
calling Begin; existing torque verification and runtime safety checks remain.

The first packet retains each actual position. Common-progress interpolation
then reaches exactly 1023/3071 with at most 5 counts per update. Small corrections
may include one stationary servo or two small corrections in the same direction;
this bounded exception does not certify absence of mechanical stress.
Final successful UART TX and new-feedback-based 200ms settlement are still
required. Subsequent stages and verified DISARMING remain unchanged.

## Timeout

The watchdog remains 15 seconds. Before EnterError, LogParkTimeout records numeric
park_phase, park_stage, communication state and command validity. For every servo
it records the final goal, commanded goal, last complete valid feedback position,
velocity, timestamp, age, final-goal error and commanded-goal tracking error.
The cached frame is reset on PARK entry and updated only from valid fresh frames.
Missing feedback is reported UNAVAILABLE, with errors NA. An old cached frame is
historical evidence, not proof of current position. A commanded goal is neither
TX success nor a servo Goal Position register readback. ERROR does not prove
Torque OFF. This fault-only log adds no UART transactions or periodic output.

## Verification

Run tools/park_reentry_check.py, tools/park_dual_check.py,
tools/parking_sequence_check.py and tools/position_settlement_integration_check.py.
Host tests cannot establish mechanical safety. Before hardware verification,
review current build flags and independently verify torque, coupling, near-target
velocity and final DISARMED/torque_off_verified telemetry. No upload or motor
operation is part of this change.
