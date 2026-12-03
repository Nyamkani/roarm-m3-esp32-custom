# Initialization, persisted calibration and Application READY

Motor `READY` is the existing boot transition. Application READY is a separate
read-only permission for ordinary MOVE, never a new motor state or torque proof.
No HOME/PARK targets, steps, torque sequence, UART timing or output gates change.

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
and validates the storage record again. MOVE/STOP physical output gates remain OFF.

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
