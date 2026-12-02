"""Validate the actual local C++ T232 formatter output, no firmware execution."""
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from app.protocol import validate_response


class CppTrackingTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('g++'), 'host g++ not installed')
    def test_firmware_formatter(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory)/'formatter'
            subprocess.run(['g++','-std=c++17','-O2','-I',str(root/'main'),
                            str(root/'main/test_position_tracking.cpp'),'-o',str(binary)], check=True)
            result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
            replies = [validate_response(json.loads(line)) for line in result.stdout.splitlines()]
            self.assertEqual(replies[0]['sample']['commanded_goal'], 2927)
            self.assertIsNone(replies[0]['sample']['servo_goal_readback'])
            self.assertIsNone(replies[1]['sample'])
