"""T221 validation and composition of firmware mapper/FK. No motion commands."""
from dataclasses import dataclass
import math
from typing import Any
from app.joint_mapper import JointAngles, PoseError, RAD_PER_COUNT, f32, to_joint_angles
from app.forward_kinematics import ForwardResult, diagnostic_shoulder_forward, forward

SERVO_IDS = (11, 12, 13, 14, 15, 16, 17)


@dataclass(frozen=True)
class PoseConfig:
    shoulder_tolerance_counts: int = 32  # JointMapper default, not HOME FSM tolerance
    stale_seconds: float = 2.0

    def __post_init__(self) -> None:
        if type(self.shoulder_tolerance_counts) is not int or self.shoulder_tolerance_counts < 0:
            raise ValueError("Invalid coupling tolerance")
        if not math.isfinite(self.stale_seconds) or self.stale_seconds <= 0:
            raise ValueError("Invalid stale threshold")


DEFAULT_CONFIG = PoseConfig()


@dataclass(frozen=True)
class DiagnosticPose:
    raw: tuple[int, ...]
    velocities: tuple[int, ...]
    joints: JointAngles
    fk: ForwardResult | None
    fk_error: str
    oldest_age_us: int
    pair_error_counts: int
    mapper_valid: bool = True
    diagnostic_fk: ForwardResult | None = None


def calculate_pose(data: dict[str, Any], config: PoseConfig = DEFAULT_CONFIG) -> DiagnosticPose:
    if not isinstance(data, dict) or type(data.get("T")) is not int or data["T"] != 221 or data.get("ok") is not True:
        raise PoseError("WAITING_FOR_FEEDBACK", "Successful T221 snapshot required")
    ids = data.get("servo_ids")
    if not isinstance(ids, list) or len(ids) != 7 or any(type(v) is not int for v in ids) or set(ids) != set(SERVO_IDS):
        raise PoseError("INVALID_ENCODER", "servo_ids must contain each ID11..17 exactly once")
    for key in ("positions", "velocities"):
        values = data.get(key)
        if not isinstance(values, list) or len(values) != 7 or any(type(v) is not int for v in values):
            raise PoseError("INVALID_ENCODER", f"{key}: seven integers required")
    age = data.get("oldest_age_us")
    if type(age) is not int or age < 0:
        raise PoseError("INVALID_FEEDBACK", "Nonnegative oldest_age_us required")
    positions = dict(zip(ids, data["positions"]))
    velocities = dict(zip(ids, data["velocities"]))
    raw = tuple(positions[i] for i in SERVO_IDS)
    try:
        q = to_joint_angles(raw, config.shoulder_tolerance_counts)
    except PoseError as exc:
        # Preserve physical encoder and coupling rejection exactly. Only display
        # raw-derived coordinates after those checks pass; no control validation.
        if any(not 0 <= v < 4096 for v in raw) or abs(raw[1]+raw[2]-4094) > config.shoulder_tolerance_counts:
            raise
        q = JointAngles(*(f32(v*RAD_PER_COUNT) for v in
                          (2047-raw[0], raw[1]-2047, raw[3]-1024, raw[4]-2047, 2047-raw[5], raw[6])))
        try:
            diagnostic = diagnostic_shoulder_forward(q)
        except ValueError:
            diagnostic = None
        return DiagnosticPose(raw, tuple(velocities[i] for i in SERVO_IDS), q, None,
                              "JOINT_RANGE_WARNING: " + str(exc) + " — raw-derived only; NOT control-valid / MOVE / safety",
                              age, abs(raw[1]+raw[2]-4094), False, diagnostic)
    try:
        fk, error = forward(q), ""
    except ValueError as exc:
        fk, error = None, str(exc)
    return DiagnosticPose(raw, tuple(velocities[i] for i in SERVO_IDS), q, fk, error, age,
                          abs(raw[1]+raw[2]-4094))


def is_stale(received_at: float | None, now: float, oldest_age_us: int = 0,
             threshold: float = 2.0) -> bool:
    """Host monotonic elapsed + firmware oldest sample age; excludes transit time."""
    if received_at is None:
        return True
    if not math.isfinite(received_at) or not math.isfinite(now) or now < received_at or oldest_age_us < 0:
        return True
    return now - received_at + oldest_age_us / 1_000_000 >= threshold
