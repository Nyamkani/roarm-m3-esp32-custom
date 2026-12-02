#!/usr/bin/env python3
"""Host execution of production shared settlement component (no UART)."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix='settlement-') as directory:
    binary = Path(directory)/'test'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(root/'main'),
                    str(root/'main/test_position_settlement.cpp'),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
