# POSITION MOVE development (physical output disabled)


## Current v0.2.4 behavior and physical tests (2026-12-06)

**Current committed development defaults:** calibration bypass = 1; T102 physical MOVE output = 1; T241 STOP output = 1. These settings are experimental, not production-safe or evidence of mechanical calibration. Later sections are historical design/test records, including older statements of default OFF and hardware NOT TESTED.

- T102 uses an absolute **six-angle radian** target, with current JointMapper and firmware raw limits; T1041 Cartesian MOVE remains rejected. T240 configures 10–300 counts/s in DISARMED only, RAM-only.
- Measured first-MOVE Shoulder hold correction admits a canonical goal within **±2 counts per Shoulder servo**, subject to existing coupling, feedback, stationary, tracking and 5-count increment tests. Other start paths retain opposed direction/minimum travel constraints. Stale absolute Shoulder goals may be rejected by INVALID_START_OR_PATH.
- T241 is a bounded software deceleration HOLD request, **not E-stop**. STOPPED_HOLD retains torque. New T102 targets can resume motion; replay of the exact stopped target may return INTERRUPTED_TARGET. A residual commanded coupling error >1 count may temporarily reject retargets without interrupting an already authorized MOVE.
- **Physical observations:** supervised PARK/FULL HOME; T102 Base movement; T241 STOP_REQUESTED then STOPPED_HOLD mid-motion; new T102 reached SETTLED. Encoder ID11 2044 → 1970 → 1953. Speed 10 counts/s. Mechanical calibration, high-speed deceleration, collision clearance and longer-term endurance were **not verified**. Host regressions and ESP-IDF 6.1 build PASS were reported by the developer; no independent GitHub Actions run was found.

See [PARK reentry and timeout diagnostics](PARK_REENTRY_DIAGNOSTICS.md) and [Application READY](APPLICATION_READINESS.md).

## Worktree baseline

- Original: `/home/kssvm/workspace/esp/workspace/roarm-m3-esp32-custom`, branch `feature/homing-fsm-gated`, SHA `6116ea932ead57837d00c5080d1b10a69ff0566c`.
- New: `/home/kssvm/workspace/esp/workspace/roarm-m3-position-move`, branch `feature/position-move`.
- Base: fetched `origin/main`, `dfd27cd754ff5ffc374922d4e5759295de724578`, containing v0.2.3.
- Original files, local main ref, GUI and KCF are not modified. Git metadata is shared. No commit/push/flash/motor test.

## Scope and interlocks

T102 previously rejected all POSITION requests; POSITION CommProcess only used hold/HOME/PARK commands. The new path has its own `MOTOR_POSITION_MOVE_OUTPUT_ENABLE=0` default. Changing it alone cannot authorize motion: ARMED, existing initialization_complete and calibration_valid, fresh valid mapped feedback, idle diagnostics and no pending control are required. No initialization/calibration setter or bypass is added. Initialization now reflects the verified current-boot INIT scan. Calibration is loaded and strictly validated from NVS; absent/unverified records remain invalid. General MOVE additionally requires current-session Application READY after FULL HOME. Default output gates remain OFF and no calibration registration interface is enabled, so stock firmware still rejects T102 physical execution. See APPLICATION_READINESS.md; positive readiness fixtures are host-only.

HOME/PARK algorithms, targets, increments, timing, settlement, torque and error policy are unchanged. T233 is BUSY while ordinary MOVE is accepted/running, just as motion cannot borrow its UART slot. Bench HOLD requests cannot overlap MOVE; a prior HOLD observer is suspended during MOVE to avoid double evaluation of the same feedback. OFF/PARK/HOME retain priority at the existing idle transaction boundary; pending requests freeze MOVE progression without introducing an ERROR. State transitions invalidate the MOVE mailbox with an epoch, preventing re-ARM replay.

## JSON (UART0 only)

- `{"T":102,"base":0.0,"shoulder":0.5,"elbow":1.5,"wrist":0.0,"roll":0.0,"hand":1.5}`: six finite radians, exact seven-field schema, no spd/acc/register options. Existing JointMapper limits and 4094 shoulder mapping apply. ACK remains `{"ok":true,"status":"accepted"}` for admission, NOT completion. Default firmware returns motor_unavailable because physical output is OFF and readiness is not established.
- `{"T":240}` queries memory only, in all states.
- `{"T":240,"max_speed":300}` sets RAM-only raw counts/s, integer 10..300, default 300. Only DISARMED with no pending command/diagnostic. Speed changes are rejected while ARMED/MOVE, so an executing target's speed cannot change unexpectedly. No EEPROM/NVS, acceleration/speed register or torque writes.
- T240 was checked against the baseline command dispatch and is unused. T234 from the preceding uncommitted implementation is retained as an alias using counts_per_second. Both report the same setting.
- Example query: `{"T":240,"ok":true,"status":"QUERY","max_speed":300,"min":10,"max":300,"output_enabled":false,"move_status":"IDLE","request_status":"IDLE","reason":"NONE"}`.
- Invalid values/unknown keys/duplicates/bools/nonfinite/fractional numbers are rejected. T211/T221/T229/T232/T233 response schemas are unchanged; T1041 stays disabled.

## Bounded goal output (not a high-level trajectory planner)

CommandTask validates T102 and publishes a fixed-size latest-target snapshot. ServoTask rechecks epoch, readiness and fresh feedback. No second UART owner or new task. At the first MOVE, goals start at current encoder positions only if stationary (velocity <=50 raw) and within 5 counts of prior HOLD. This bounds the initial capture discontinuity. At retarget, goals start at the last commanded positions, not feedback; there is no stationary requirement and no output jump.

`position_move::Limiter` uses a common normalized progress fraction for the seven raw targets. `configured_speed * elapsed_time` accumulates fractional counts; consumption is capped to 5 counts per execution, so delayed cycles cannot cause a catch-up burst. At 10ms the default permits 3 counts. The slowest-progress axis determines the shared fraction; faster requested distances remain within the configured maximum. Endpoint clamping prevents overshoot. Speed means goal change rate, NOT physical servo velocity. There is no path planning, IK execution, collision avoidance, acceleration or jerk shaping.

General MOVE raw bounds are explicit: base/roll 0..4095, shoulder and wrist 1023..3071, elbow 1024..3071, gripper 700..3396. Starts and targets must pass; no clipping. This deliberately rejects edge feedback that the readback mapper tolerates by one count. The HOME/PARK policies are NOT changed.

MOVE-specific shoulder trial admission is independent of PARK: initial sum error <=10 counts, final sum exactly 4094, opposed directions. With a nonzero offset, each servo must have at least 50 counts of opposed travel so correction is spread over multiple bounded updates. Same-direction/one-sided/in-place correction is rejected. These conservative provisional values are NOT proof of mechanical safety. During execution, actual feedback uses JointMapper's 32-count coupling tolerance and a separately declared MOVE tracking limit of 160 counts per servo. No PARK helper, goals, or start-pose policy is imported. Both shoulder goals share progress and the existing SYNC_WRITE packet; rounding may cause one count of sum variation.

## One-shot / retarget / HOLD policy

A valid one-shot T102 continues toward its approved target even if no more host commands arrive. The prior 1-second lease was REMOVED; UART0 silence does not trigger OFF, PARK or ERROR. Watchdog and servo feedback supervision remain independent: budget is ideal longest-axis duration plus 5 seconds, and serial delays may cause conservative timeout. Repeated identical targets cannot reset that watchdog or restart a completed move.

A different valid T102 can replace a moving target, continuously from the previous command. Latest unconsumed target wins; no unbounded queue. ServoTask validates a candidate limiter before replacing the current one. A rejected replacement is reported in request_status/reason while the prior approved move continues. No automatic retry of a rejected snapshot. Each new accepted goal resets settlement and its watchdog; this supports target replacement, not a finalized streaming control contract.

Execution diagnostics: IDLE -> ACCEPTED -> RUNNING -> SETTLED (HOLD). request_status separately reports ACCEPTED/REJECTED. Final Goal transmission and shared Observer checks require new feedback, +/-10 position, +/-50 velocity, <=2 position span and 200ms continuous stability. Retarget/states reset the observer; bench HOLD evaluation is suspended while MOVE uses it. Completion retains torque and holds the final target, with no automatic PARK/OFF.

OFF/PARK/HOME requests keep priority at the existing idle UART boundary; pending requests freeze MOVE progression. State transitions invalidate queued epochs and mark active requests INTERRUPTED, or UNKNOWN on ERROR. Diagnostics distinguish NOT_READY, INVALID_START_OR_PATH, TRACKING_ERROR, FEEDBACK_ERROR, COMM_ERROR, WATCHDOG, CLOCK_ERROR and generic SERVO_ERROR. A rejected request does not imply the prior approved move stopped. ERROR/UNKNOWN does not prove physical stop or Torque OFF. Feedback mapping/range faults use FEEDBACK_ERROR; low-level UART recovery uses COMM_ERROR. Existing communication escalation remains unchanged.

T234/T240 status is not a safety-rated stop or request-ID protocol. Future streaming silence behavior remains unimplemented; the current interface is explicitly one-shot with optional target replacement. Physical output must stay OFF until that system-level policy and independent readiness/calibration are verified.

## Reproduction / validation

Only in the new worktree:

```sh
source /home/kssvm/.espressif/v6.1/esp-idf/export.sh
idf.py -B build build
python3 tools/position_move_check.py
```

The host harness compiles actual ArmCommandInterface, production MOVE/settlement adapters and T240/T234 dispatch with real cJSON/JointMapper and fake clock/feedback. It tests output OFF and simulated ON without modifying production readiness flags. Coverage: finite fields/limits, T1041 rejection, speed validation, 10ms/irregular/fractional increments, delayed cap, no overshoot, continuous retarget at nonzero velocity, one-shot execution after >1s silence, final HOLD, coupling/tracking rejection, epoch invalidation, pending PARK priority and watchdog. Existing PARK v0.2.3/HOME/settlement/T232/T233 regressions and joint/FK host tests are also run.

Build PASS is not physical validation. GUI/KCF, calibration/initialization implementation, persistent speed, acceleration, high-level trajectories, streaming-loss stop and hardware E-stop integration are excluded. Before enabling physical MOVE, independently validate mechanical limits, pairing/torque sharing, clearances, current/temperature/oscillation, actual velocity response, UART worst-case timing, watchdog margin and stop behavior. Hardware: NOT TESTED. No commit/push/PR/flash/motor execution.

## Shoulder retarget correction (baseline 088bf9c)

Reproduced before modification: commanded ID12/13=2000/2093 to 2010/2084
was rejected because Begin reused the measured-start minimum 50-count travel.
The measured-start policy above remains unchanged, including stationary/HOLD
matching, coupling <=10 and opposed minimum travel for a nonzero offset.

Only an active MOVE uses `StartSource::COMMANDED_RETARGET`, starting at the
previous command. Its independent quantization allowance is **one count**;
this is not a mechanical feedback tolerance. Final targets must sum to 4094,
same-direction motion is rejected, and raw bounds still apply. A one-sided
one-count correction is allowed only for this commanded quantization case.
Offsets greater than one are conservatively rejected even if an initial
measured-offset trajectory is still progressing; the old approved trajectory
continues. Retrying later is the caller's decision, not an automatic retry.

Begin emits the unchanged previous command. The existing common progress and
signed integer truncation are retained: opposing shoulder distances differ by
at most one count, so their truncated contributions leave the sum within
4094 +/-1 and exactly 4094 at completion. No forced mirroring or clipping is
introduced. Each coordinate changes by at most five counts per update; fractional
elapsed-time speed accounting is unchanged. Actual feedback still independently
passes the 32-count coupling check and 160-count per-servo tracking check before
any replacement is considered. Rejected candidates never replace the active
limiter. Repeated identical goals retain the original watchdog and settlement.

Host coverage adds sum4093/4094/4095, small and reversed targets, stationary
shoulder/other-axis moves, identical goals, one-sided quantization correction,
150 replacements for each of three speeds and three offsets (1350 total),
common-fraction verification and intermediate per-axis bounds. Parser/production
adapter tests verify small retarget admission and rejected offset=2 replacement
preserving the old move. Observed retarget coupling error <=1 count and maximum
per-servo increment 5 counts. Physical output remains OFF; mechanical behavior
and torque sharing are NOT TESTED.

## T241 deceleration STOP (baseline 87d2433)

This section replaces the preceding encoder-capture STOP implementation.
T241 request/query schemas and T240/T234 fields are unchanged. `SETTLING` is a new
move_status string; clients must not interpret STOPPING or ACK as completion.
`{"T":241,"cmd":1}` submits, `{"T":241}` queries. Both physical MOVE/STOP gates
remain OFF, and initialization/calibration readiness stays unmodified. Default
firmware rejects submission; only host fixtures enable simulated outputs.

```
RUNNING -> STOP_REQUESTED -> STOPPING -> SETTLING -> STOPPED_HOLD
                        \-> UNKNOWN (preflight/feedback/TX/timeout/clock error)
normal MOVE -> SETTLED
active STOP or STOPPED_HOLD -> PARK/HOME/OFF transition -> INTERRUPTED
```

### Command velocity and shared deceleration

`Limiter::Advance` now records its actual normalized progress increase divided
by actual elapsed microseconds. Progress is in millionths of a raw count, so
this ratio is counts/s. It reflects fractional progress and the existing delayed
update cap, not noisy integer encoder velocity and not an unconditional T240
speed. Endpoint-limited progress gives a lower rate; a subsequent stationary
update establishes zero. Begin/retarget clears rate history. STOP before the
first positive-time Advance is UNKNOWN, rather than guessing a rate. Existing
T102 target outputs, speed configuration and interpolation are unchanged.

`position_stop.h` contains a separate fixed-size DecelerationLimiter. It starts
at the last commanded integer goals with no encoder recapture or symmetry jump.
All axes retain the MOVE direction ratios (signed axis distance / longest-axis
distance). They share one scalar velocity and integrated displacement.

Trial deceleration a = 300 counts/s^2. With commanded scalar rate v:
- ideal time t = v/a;
- conservative preflight distance d = v^2/(2a);
- each axis distance = its signed direction ratio times d.

| v (counts/s) | ideal t | scalar d (counts) |
|---|---|---|
| 10 | 33.33ms | 0.1667 |
| 100 | 333.33ms | 16.6667 |
| 300 | 1s | 150 |

Integrate the trapezoidal velocity profile up to zero, preserving fractional
counts. Each update consumes at most five counts of scalar displacement. Long
wall-clock delays still reduce velocity according to elapsed time, but excess
travel is discarded (no backlog/catch-up). Thus actual generated distance can
be shorter than the conservative preflight distance. These are command-space
calculations, not actual motor braking predictions. Integer quantization can
produce a one-count step after several fractional updates; it is not a claim
that discrete per-tick count/dt equals the continuous speed exactly.

Continuous endpoints of all seven coordinates must remain inside MOVE raw
bounds before starting. Insufficient range is rejected, never clipped to pass.
Starting commanded shoulder sum must be 4094 +/-1, directions opposed or zero.
The continuous pair-sum interval must remain within +/-1; opposite signed
truncation then yields the floor/ceiling of that sum. Every generated output is
also checked for raw bounds, sum error <=1 and individual increment <=5. Final
HOLD may retain a one-count quantization offset; no unilateral correction is
added. No direction reversal or PARK algorithm reuse occurs.

### ServoTask and faults

CommandTask CASes RUNNING to STOP_REQUESTED. ServoTask invalidates the MOVE epoch,
checks fresh valid feedback, joint range, measured coupling <=32 and per-axis
tracking <=160, then initializes deceleration from its own previous command.
Unknown rate, insufficient range or invalid commanded coupling produces
UNKNOWN with STOP_RATE_UNAVAILABLE, STOP_INSUFFICIENT_RANGE or
STOP_COMMAND_COUPLING respectively. Clock reversal reports STOP_CLOCK_ERROR;
invalid command or generated increment reports STOP_INVALID_COMMAND or
STOP_INCREMENT_ERROR. Feedback admission failure produces
STOP_HOLD_UNSAFE/UNKNOWN (legacy reason name retained; no encoder HOLD is sent).
Actual velocity is used by final settlement, not inserted as command velocity.
No current-position capture threshold or stationary-speed prerequisite remains.

STOPPING advances only the dedicated limiter; every cycle still checks actual
feedback coupling/tracking. On zero command velocity it freezes goals, resets
the shared observer and enters SETTLING. Successful final UART TX plus new fresh
feedback must meet +/-10 position error, <=50 raw velocity, <=2 span and 200ms
continuous stability before STOPPED_HOLD. A five-second total STOP deadline
covers deceleration and settlement. Repeated feedback does not accumulate time.
Clock reversal, invalid generated targets, stale feedback, UART or tracking
fault yields UNKNOWN using the existing ERROR policy, with no automatic OFF.

Existing OFF/PARK/HOME mailbox requests retain idle-boundary priority; STOP
never overwrites that mailbox. A packet already in flight cannot be recalled.
T102 is blocked in STOP_REQUESTED/STOPPING/SETTLING/UNKNOWN. Identical interrupted
target retransmission after STOPPED_HOLD remains rejected; a different target
must pass normal first-MOVE admission. STOPPED_HOLD now becomes INTERRUPTED on
subsequent motor-state changes, and cannot remain current after a new ARM cycle.
No historical STOP result field was added. Epoch invalidation is unchanged.

First UART failure aborts MOVE/STOP immediately and invalidates feedback/epoch.
Even if generic communication recovers, ARMED+UNKNOWN suppresses new position
writes and T102; no trajectory restarts. UNKNOWN remains latched for this phase,
requiring operator investigation and supervised restart. Servos may continue
executing their previously stored goals. UNKNOWN is not physical braking or
Torque OFF verification.

T0 remains asynchronous no-park OFF, not hardware E-stop. KCF command silence
does not cancel one-shot T102. Existing legacy ON/OFF/PARK mailbox stores may
overwrite each other; safety-rated arbitration and heartbeat are out of scope.

### Verification and remaining risk

Host tests reuse actual MOVE/STOP adapter, ChangeState prefix, communication
failure and SYNC_WRITE gating plus real JSON parsing and settlement. Tests cover
10/100/300 rates, both directions, pair offsets -1/0/+1, fixed/irregular/long-delay
updates, analytic velocity/distance, no-history rejection, insufficient range,
invalid/backward time, runtime feedback faults, request races, no replay,
duplicate feedback and STOPPED_HOLD state transitions. Output gate combinations
OFF/OFF, ON/OFF and simulated ON/ON are tested. Existing 1350 retarget replacements
remain covered. These deterministic tests do not exercise real FreeRTOS timing.

Before physical enable: inertia/gravity, actual deceleration vs command rate,
PID response, shoulder load sharing, bounds/calibration margin, current/heat,
oscillation, UART timing and independent hardware E-stop need validation.
300 counts/s^2 is a software trial parameter, NOT a proven mechanical safety
value. Mechanical braking, torque safety and FreeRTOS concurrency: NOT TESTED.

Validation: nine host regression scripts PASS, including existing HOME/PARK,
T232/T233 and 1350 retargets. Deceleration test maximum observed pair-sum error:
1 count; maximum individual increment: 5 counts. ESP-IDF v6.1 project build PASS;
local log `build/deceleration-stop-build.log`. `git diff --check` PASS. Original
worktree untouched; no commit/push/PR/flash/motor operation.


## Measured shoulder hold correction

A first MOVE with a canonical shoulder goal within **2 counts per servo** of
fresh measured feedback may use common-progress interpolation even if the old
50-count opposed-travel condition is not met. Example: measured 1695/2397,
requested 1695/2399, plus a Base move. This small diagnostic trial envelope is
separate from START_COUPLING_LIMIT (unchanged at 10), feedback coupling (32)
and tracking (160). Canonical target sum 4094 and joint ranges remain required.
Outside this envelope the original opposed-direction/minimum-travel checks apply.

Begin preserves both actual positions; there is no immediate mirror/projection.
Each axis advances at the existing rate, capped at 5 counts per update. Small
same-direction corrections are admitted only inside the 2-count envelope; this
is not proof of mechanical safety. First-MOVE feedback/HOLD agreement and
stationary checks in MotorInterface are unchanged.

Deceleration STOP inherits the admitted measured path's initial coupling envelope
(maximum 4 counts for this exception), rather than assuming every command sum is
already within one count. It checks the continuous endpoint and every integer
output; it never snaps to symmetry. Existing paths retain their one-count STOP
envelope. A stop whose endpoint leaves its envelope is still rejected. STOP
settlement and feedback/tracking checks are unchanged. Retarget admission remains
strict: while a residual exceeds one count a replacement can be rejected, without
interrupting the active move. The final MOVE goal remains exactly canonical.

Run `python3 tools/position_move_hold_check.py` and the existing
`tools/position_move_check.py`. Physical stress and braking remain unverified.
Output gate settings, Application READY, Calibration, HOME and PARK are unchanged.
