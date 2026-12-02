"""Compile unmodified firmware mapper/FK as a host numerical oracle."""
from pathlib import Path
import random
import shutil
import subprocess
import tempfile
import unittest
from app.joint_mapper import HOME_REFERENCE_RAW, to_joint_angles
from app.forward_kinematics import forward

NORMAL = (HOME_REFERENCE_RAW, (2047, 2047, 2047, 2048, 2047, 2047, 2047),
          (1800, 2200, 1894, 2000, 2200, 1900, 1800),
          (2400, 1700, 2394, 2700, 1700, 2400, 2600))


class CppKinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("g++")
        if not compiler:
            raise unittest.SkipTest("g++ required for real firmware numerical comparison")
        cls.temp = tempfile.TemporaryDirectory(prefix="roarm-fk-")
        cls.addClassCleanup(cls.temp.cleanup)
        cls.binary = str(Path(cls.temp.name)/"oracle")
        root = Path(__file__).resolve().parents[2]
        subprocess.run([compiler, "-std=c++17", "-O2", "-I", str(root/"main"),
                        str(root/"gui/tests/firmware_pose_oracle.cpp"), str(root/"main/joint_mapper.cpp"),
                        str(root/"main/arm_kinematics.cpp"), "-o", cls.binary], check=True, capture_output=True)

    def compare(self, raws, tolerance=32):
        wire = "".join(" ".join(map(str, (tolerance, *raw)))+"\n" for raw in raws)
        lines = subprocess.run([self.binary], input=wire, text=True, capture_output=True, check=True).stdout.splitlines()
        self.assertEqual(len(lines), len(raws))
        valid_count = 0
        for raw, line in zip(raws, lines):
            values = list(map(float, line.split()))
            with self.subTest(raw=raw, tolerance=tolerance):
                try:
                    q = to_joint_angles(tuple(raw), tolerance)
                except ValueError:
                    self.assertEqual(values[0], 0)
                    continue
                self.assertEqual(values[0], 1)
                self.assertEqual(q.values(), tuple(values[2:8]))
                try:
                    result = forward(q)
                except ValueError:
                    self.assertEqual(values[1], 0)
                    continue
                self.assertEqual(values[1], 1)
                valid_count += 1
                # cosf/sinf may differ by one float32 ULP from rounded Python
                # double libm results. xyz tolerance is 0.0001 mm, not physical accuracy.
                for py, cpp in zip(result.xyz, values[8:11]):
                    self.assertAlmostEqual(py, cpp, delta=1e-4)
                for py, cpp in zip((result.t, result.r, result.g), values[11:]):
                    self.assertAlmostEqual(py, cpp, delta=1e-12)
        return valid_count

    def test_four_normal_poses_including_home(self):
        self.assertEqual(self.compare(NORMAL), 4)

    def test_reported_field_sample(self):
        self.assertEqual(self.compare([(2042, 1697, 2398, 2942, 1555, 2048, 2044),
                                       (2046, 1022, 3075, 3031, 2051, 2048, 2044)]), 1)

    def test_boundaries_and_coupling(self):
        raws = []
        for index in range(7):
            for value in (-1, 0, 699, 700, 701, 1022, 1023, 1024, 1025, 2047, 3070, 3071, 3072, 3073, 3395, 3396, 3397, 4095, 4096):
                raw = list(NORMAL[1])
                raw[index] = value
                if index == 1:
                    raw[2] = 4094-value
                raws.append(raw)
        for offset in (-33, -32, 32, 33):
            raw = list(NORMAL[1]); raw[2] += offset; raws.append(raw)
        self.compare(raws)
        self.compare([NORMAL[1]], tolerance=-1)

    def test_deterministic_random_poses(self):
        rng = random.Random(42)
        raws = []
        for _ in range(150):
            shoulder = rng.randint(1100, 2950)
            raws.append((rng.randint(1, 4094), shoulder, 4094-shoulder+rng.randint(-32, 32),
                         rng.randint(1024, 3071), rng.randint(1100, 2950), rng.randint(1, 4094), rng.randint(701, 3395)))
        self.assertEqual(self.compare(raws), 150)
