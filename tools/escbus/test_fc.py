#!/usr/bin/env python3
"""Compile and test the production ESC Bus codec, safety policy and UART divider.

Reference: https://github.com/ArduPilot/ardupilot
AP_FLAKE8_CLEAN
"""
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory(prefix="escbus-fc-") as temp:
        binary = Path(temp) / "test_protocol"
        subprocess.run([
            os.environ.get("CXX", "g++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g",
            str(root / "libraries/AP_ESCBase/tests/test_protocol.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
