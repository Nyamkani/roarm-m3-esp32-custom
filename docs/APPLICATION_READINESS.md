# Initialization, persisted calibration and Application READY

Motor `READY` is the existing boot transition. Application READY is a separate
read-only permission for ordinary MOVE, never a new motor state or torque proof.
No HOME/PARK targets, steps, torque sequence, UART timing or output gates change.

## Current v0.2.4 development build (2026-12-06)

Actual committed defaults: `MOTOR_CALIBRATION_TEST_BYPASS=1`, `MOTOR_POSITION_MOVE_OUTPUT_ENABLE=1`, `MOTOR_POSITION_STOP_OUTPUT_ENABLE=1`. Development bypass replaces **only** calibration admission; it does not mark `calibration_valid=true`, register an NVS reference, or verify mechanical calibration. Other readiness checks still apply. The operator-reported physical sequence was PARK/FULL HOME → T102 MOVE → T241 STOPPED_HOLD → different T102 MOVE to SETTLED. No safety-rated stop, power-loss calibration persistence or full-load verification is claimed.

The underlying NVS format, initialization requirements and earlier test history below remain applicable, except where the historic **OFF-by-default / NOT TESTED** status is explicitly superseded by this current-build note.

## Initialization

Before ServoTask starts, NVS is initialized and calibration is loaded once.
The existing INIT two-pass scan must finish with all seven replies, matching
Operating Mode, verified scan and zero retained-torque mask. Only then is
`initialization_complete` true. Retained torque still enters BOOT_RECOVERY;
mode/communication errors still enter ERROR. INIT/recovery, BOOT_RECOVERY and
ERROR clear this completion flag. A successful diagnostic rescan in this boot
can establish it again. Calibration and HOME are not INIT prerequisites.

## Calibration record

`arm_cal/reference` is an 81-byte NVS blob: little-endian magic CAL1 (4), schema
version (4), byte length (4), generation (4), seven ID/zero/direction/min/max
entries (8 each), shoulder sum (4), mechanical verification byte (1), CRC32 (4).
CRC32 uses polynomial 0xedb88320, initial/final XOR 0xffffffff. No compiler
padding is serialized. NVS commit provides storage atomicity; CRC is accidental
corruption detection, not authentication or physical verification.

Load checks length, magic, schema, CRC, boolean encoding, IDs 11..17, ranges,
directions, shoulder reference consistency and `IsStructurallyValid`.
`persisted` means a record was found, `record_verified` means integrity and
structure passed. Neither means mechanically calibrated. The mechanical flag
must already exist in a separately approved record; CRC/INIT/HOME never creates it.
Storage failures never trigger automatic NVS erase, replacement or default calibration.

This implementation keeps the existing fixed JointMapper. Valid calibration
must **exactly** match its raw coordinate origins, directions, and the ordinary
MOVE permitted raw envelope:

| ID | zero_raw | direction | min..max |
|---|---:|---:|---|
|11|2047|-1|0..4095|
|12|2047|+1|1023..3071|
|13|2047|-1|1023..3071|
|14|1024|+1|1024..3071|
|15|2047|+1|1023..3071|
|16|2047|-1|0..4095|
|17|0|+1|700..3396|

Shoulder reference sum must equal 4094. These are compatibility rules extracted
from `joint_mapper.cpp` and `position_move.h`, **not measured calibration data**.
No record is synthesized from this table. HOME_REFERENCE_RAW is not joint zero.
A coordinate origin can lie outside the permitted travel envelope: Gripper
uses absolute angle/counts and its zero is 0, while commanded raw must be
700..3396. Structural validation therefore checks zero against physical encoder
0..4095 separately from operational min/max. It does not relax MOVE ranges.

`StoreApproved` is disabled by default (`ARM_CALIBRATION_REGISTRATION_ENABLE=0`).
There is no JSON or GUI registration command. Its protected implementation requires
explicit physical approval, a mechanically verified record, compatibility and a
nonzero generation; it writes and commits only outside control tasks. It is tested
with a mock NVS and an explicitly enabled host build. A real measurement and
approval/provenance workflow is **not implemented**. Do not enable this macro or
install test fixtures on a robot. Reboot is required after a future approved save;
the runtime calibration snapshot is immutable after task creation.

## Session readiness

Application READY requires initialized, valid calibrated, ARMED, current-session
successful FULL HOME, fresh valid seven-servo feedback, valid raw ranges/coupling,
no MOVE UNKNOWN and no pending manual control request. Feedback validity is
published by ServoTask as a 32-bit oldest timestamp (ms+1, zero invalid), avoiding
an extra reader on the single-consumer feedback snapshot. Age must be strictly
less than 30ms; rounding is conservative. The existing 30ms firmware limit is not
increased. READY can be withheld temporarily by stale data; a communication error
revokes the FULL HOME session latch so recovery cannot silently restore it.

HOME entry clears the latch; BASE_ONLY never grants it. FULL success grants it
only after existing final feedback, joint bounds, velocity, reference and coupling
checks, and only with valid INIT/calibration. PARK, DISARMING/OFF, ERROR,
FAULT_HOLD, BOOT_RECOVERY and a new arming session require a new FULL HOME.
MOVE RUNNING/SETTLED and STOPPING/SETTLING/STOPPED_HOLD retain session readiness
while feedback is safe. UNKNOWN blocks permission; no prior motion is replayed.
Reboot never restores session HOME evidence from NVS.

Reasons (first failing condition): INITIALIZATION_REQUIRED, CALIBRATION_REQUIRED,
NOT_ARMED, MOVE_UNKNOWN, CONTROL_PENDING, HOME_REQUIRED, FEEDBACK_UNSAFE, READY.
No Calibration invalidation/register API is provided in this phase; reboot loads
and validates the storage record again. MOVE/STOP physical output gates are ON in the v0.2.4 committed development build (readiness still applies).

## Protocol and GUI

T211 retains existing fields and adds `application_ready` and
`application_ready_reason`; `move_allowed` uses the same decision. This permission
is independent of T240/T241 physical output gates. T219 reports COMPLETED,
IN_PROGRESS or NOT_INITIALIZED, initialization/calibration/readiness and reason.
`execution_enabled=false` still means no T218 initialization execution interface.
T220 exposes persisted/schema/record_verified/calibration_valid/zero_raw/direction/
raw_limits/shoulder_pair_sum_raw plus mechanical_reference_verified,
mapper_compatible, calibration_reason, generation and registration_enabled=false.
Missing/invalid records have null reference entries. Structurally valid but
mechanically unverified or incompatible records are visible but never authorize MOVE.

GUI Status and Position Move display readiness and reasons; Manual Control shows
it separately without changing Servo ON/PARK/HOME/OFF admission. T219/T220 buttons
show INIT and persistence/physical verification separately. Fresh T211 is the only
MOVE admission source; older firmware missing application_ready is fail-closed.
No GUI field can set READY or register calibration. Existing approval/recheck,
single Worker, unknown reconciliation and raw-JSON write restrictions remain.

## Verification and hardware limits

Run `python3 tools/application_readiness_check.py` for real record/store code with
mock NVS, real INIT/readiness hooks and source placement checks. Existing HOME/PARK,
MOVE, settlement, T232/T233 host checks remain. GUI unit tests and offscreen smokes
exercise permission denial, fields, FULL HOME refresh and existing manual controls.

NOT TESTED: physical boot torque scans, actual flash persistence/power-loss,
mechanical reference measurement, real HOME accuracy, MOVE/STOP physical behavior.
Before any future output enablement independently verify reference sign/origin/
travel limits, approved registration, power-cycle behavior, session invalidation,
UART loss and a supported physical emergency-stop arrangement.


## Development Calibration Bypass

`main/application_readiness.h`의 `MOTOR_CALIBRATION_TEST_BYPASS` 현재 커밋 기본값은 **1**입니다 (개발용).
개발 빌드에서 1로 설정하면 READY의 Calibration 허가 조건과 검증된 FULL HOME
성공 이력 저장 조건에서만 Calibration 유효성을 대체합니다. 제조사 고정
JointMapper 좌표계를 사용하며 영점·범위·목표·NVS 데이터는 변경하지 않습니다.
`calibration_valid`는 실제 검증 결과 그대로이며, T211/T219의 별도 boolean
`calibration_bypass_active`가 컴파일 플래그 활성 여부를 표시합니다(이미 정식
Calibration이 유효한 경우에도 플래그가 켜져 있으면 true).

INIT, 현재 세션 FULL HOME, ARMED, 피드백 최신성·관절 범위·Shoulder 커플링,
UNKNOWN/통신 오류/수동 명령 대기 차단은 유지합니다. Servo OFF/PARK/오류 등은
기존대로 READY를 해제합니다. GUI는 최신 T211의 READY와 기존 조건을 확인한
뒤 실제 Calibration 또는 명시적인 bypass=true 중 하나를 요구합니다.
GUI에는 bypass를 켜는 제어 기능이 없으며, 개발용 우회를 정식 보정과 구분해
표시합니다. 신규 필드가 없으면 우회는 허용하지 않습니다.

Bypass는 물리적으로 보정된 기구임을 보증하지 않습니다. 이번 변경에서는
`MOTOR_POSITION_MOVE_OUTPUT_ENABLE=1`, `MOTOR_POSITION_STOP_OUTPUT_ENABLE=1`이
현재 커밋된 개발용 기본값입니다. 2026-12-06 UART CLI 실기 MOVE→STOP→새 목표 MOVE가 보고되었으며, 정식 NVS calibration 등록·실제 기구 보정은 미검증입니다.
