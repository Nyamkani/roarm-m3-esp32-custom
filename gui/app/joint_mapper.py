"""Equivalent to main/joint_mapper.cpp, including float32 storage and FK checks."""
from dataclasses import dataclass
import math
import struct

RAD_PER_COUNT = 2 * math.pi / 4096
HOME_REFERENCE_RAW = (2043, 1703, 2386, 2927, 1549, 2048, 2046)  # test/reference only


def f32(value: float) -> float:
    return struct.unpack('f', struct.pack('f', value))[0]


class PoseError(ValueError):
    """Machine-readable failure category; text retains the precise cause."""
    def __init__(self, state: str, message: str) -> None:
        super().__init__(message)
        self.state = state


@dataclass(frozen=True)
class JointAngles:
    base: float
    shoulder: float
    elbow: float
    wrist: float
    roll: float
    gripper: float

    def values(self) -> tuple[float, ...]:
        return (self.base, self.shoulder, self.elbow, self.wrist, self.roll, self.gripper)


def to_joint_angles(raw: tuple[int, ...], shoulder_tolerance_counts: int = 32) -> JointAngles:
    if type(shoulder_tolerance_counts) is not int or shoulder_tolerance_counts < 0:
        raise ValueError("Invalid shoulder tolerance")
    if len(raw) != 7 or any(type(v) is not int or not 0 <= v < 4096 for v in raw):
        raise PoseError("INVALID_ENCODER", "Encoder counts must be seven integers in 0..4095")
    error = abs(raw[1] + raw[2] - 4094)
    if error > shoulder_tolerance_counts:
        raise PoseError("INVALID_SHOULDER_COUPLING", f"Shoulder coupling invalid: abs(ID12+ID13-4094)={error} > {shoulder_tolerance_counts}")
    q = JointAngles(*(f32(v * RAD_PER_COUNT) for v in
                      (2047-raw[0], raw[1]-2047, raw[3]-1024, raw[4]-2047, 2047-raw[5], raw[6])))
    if not -math.pi/2-RAD_PER_COUNT <= q.shoulder <= math.pi/2+RAD_PER_COUNT:
        raise PoseError("INVALID_ENCODER", f"Shoulder feedback outside firmware range: ID12={raw[1]}, angle={math.degrees(q.shoulder):.3f} deg")
    if not 1024 <= raw[3] <= 3071 or not 700 <= raw[6] <= 3396:
        raise PoseError("INVALID_ENCODER", "Elbow (1024..3071) / Gripper (700..3396) feedback outside firmware range")
    return q


def to_servo_positions(q: JointAngles) -> tuple[int, ...]:
    """Forward() uses this stricter command-domain validation, not feedback limits."""
    values = tuple(f32(v) for v in q.values())
    limits = ((-math.pi, math.pi), (-math.pi/2, math.pi/2), (0, math.pi),
              (-math.pi/2, math.pi/2), (-math.pi, math.pi), (700*RAD_PER_COUNT, 3396*RAD_PER_COUNT))
    if any(not math.isfinite(v) or not lo <= v <= hi for v, (lo, hi) in zip(values, limits)):
        raise ValueError("FK invalid: ToServoPositions joint limits (including float32 boundaries)")
    # C++ lround rounds halfway away from zero, unlike Python round().
    def delta(v: float) -> int:
        n = v * (4096.0 / (2.0 * math.pi))
        return math.floor(n + .5) if n >= 0 else math.ceil(n - .5)
    b, s, e, w, r, g = map(delta, values)
    result = (2047-b, 2047+s, 2047-s, 1024+e, 2047+w, 2047-r, g)
    if any(not 0 <= v < 4096 for v in result):
        raise ValueError("FK invalid: encoder representability")
    return result
