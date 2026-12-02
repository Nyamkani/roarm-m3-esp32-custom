"""Firmware FK endpoints + explicitly schematic frame/glyph extension.

Not a calibrated rigid-body chain. Firmware defines xyz/t/r/g, not SE(3).
"""
from dataclasses import dataclass, replace
import math
from app.joint_mapper import JointAngles, f32, to_servo_positions

Vec3 = tuple[float, float, float]
L2A, L2B = 236.82, 30.00
L3A, L3B = 144.49, 0.0
L4A, L4B = 171.67, 13.69
EOAT_A, EOAT_B = 0.0, 0.0
LENGTHS = (math.hypot(L2A, L2B), math.hypot(L3A, L3B), math.hypot(L4A+EOAT_A, L4B+EOAT_B))
OFFSETS = (math.atan2(L2B, L2A), math.atan2(L3B, L3A), math.atan2(L4B+EOAT_B, L4A+EOAT_A))


def add(a: Vec3, b: Vec3) -> Vec3:
    return tuple(x+y for x, y in zip(a, b))


def scale(a: Vec3, k: float) -> Vec3:
    return tuple(x*k for x in a)


@dataclass(frozen=True)
class JointFrame:
    name: str
    origin: Vec3
    axis: Vec3
    inferred: bool = False


@dataclass(frozen=True)
class ForwardResult:
    points: tuple[Vec3, ...]  # shoulder origin, elbow, wrist pitch, terminal point
    link_directions: tuple[Vec3, ...]
    t: float
    r: float
    g: float
    frames: tuple[JointFrame, ...]
    roll_direction: Vec3
    gripper_coordinate: float  # normalized command coordinate, NOT measured aperture
    fingers: tuple[tuple[Vec3, Vec3], ...]  # glyphs, NOT mechanical dimensions

    @property
    def xyz(self) -> Vec3:
        return self.points[-1]


def forward(q: JointAngles) -> ForwardResult:
    q = JointAngles(*(f32(v) for v in q.values()))
    to_servo_positions(q)  # exact firmware Forward() admission policy
    return _geometry(q)


def diagnostic_shoulder_forward(q: JointAngles) -> ForwardResult:
    """Visualization ONLY, at most 4 counts beyond ±90°; no command validity.

    Check other axes independently with neutral shoulder, but evaluate the
    original, UNCLIPPED shoulder in geometry. Never used by forward().
    """
    if not all(math.isfinite(v) for v in q.values()) or not math.pi/2 < abs(q.shoulder) <= math.pi/2 + 4*2*math.pi/4096:
        raise ValueError("Outside small shoulder diagnostic margin")
    to_servo_positions(replace(q, shoulder=0.0))
    return _geometry(q)


def _geometry(q: JointAngles) -> ForwardResult:
    b, s, e, w, r, g = q.values()
    a2 = math.pi/2-(s+OFFSETS[0])
    a3 = math.pi/2-(e+s+OFFSETS[1])
    a4 = math.pi/2-(e+s+w+OFFSETS[2])
    # Firmware std::cos/sin(float base) returns float, unlike Python math.
    # Rounded double libm can differ from native cosf/sinf by one float32 ULP.
    cb, sb = f32(math.cos(b)), f32(math.sin(b))
    def direction(angle: float) -> Vec3:
        return (math.cos(angle)*cb, math.cos(angle)*sb, math.sin(angle))
    directions = tuple(direction(a) for a in (a2, a3, a4))
    points: list[Vec3] = [(0., 0., 0.)]
    for length, axis in zip(LENGTHS, directions):
        points.append(add(points[-1], scale(axis, length)))
    tilt = s+e+w-math.pi/2
    tool = direction(-tilt)  # nominal longitudinal tool axis, excluding fixed offset tE
    side = (-math.sin(b), math.cos(b), 0.)
    up = (-math.sin(-tilt)*math.cos(b), -math.sin(-tilt)*math.sin(b), math.cos(-tilt))
    rolled = add(scale(side, math.cos(r)), scale(up, math.sin(r)))
    normalized = (g / (2*math.pi/4096) - 700) / (3396-700)
    # Units here are display glyph units in model space, never aperture in mm.
    fingers = tuple((add(points[-1], scale(rolled, sign*6)),
                     add(add(points[-1], scale(tool, 32)), scale(rolled, sign*(6+24*normalized))))
                    for sign in (-1, 1))
    frames = (JointFrame("Base ID11", points[0], (0., 0., 1.)),
              JointFrame("Shoulder ID12/13", points[0], side),
              JointFrame("Elbow ID14", points[1], side),
              JointFrame("Wrist pitch ID15", points[2], side),
              JointFrame("Roll ID16*", points[3], tool, True),
              JointFrame("Gripper ID17*", points[3], rolled, True))
    return ForwardResult(tuple(points), directions, tilt, r, g, frames, rolled, normalized, fingers)
