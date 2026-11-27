#!/usr/bin/env python3
"""Compile and test the production ESC Bus codec, safety policy, session gate, typed transfer session, provisioning passthrough and UART divider.

Reference: https://github.com/ArduPilot/ardupilot
AP_FLAKE8_CLEAN
"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    root = Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory(prefix="escbus-fc-") as temp:
        binary = Path(temp) / "test_protocol"
        # The frame corpus comes from the shared generator, not from a copy
        # here: the ESC parser decodes the same bytes this encoder produces.
        header = Path(temp) / "escbus_generated_vectors.h"
        with open(header, "wb") as output:
            subprocess.run([
                sys.executable, str(root / "tools/escbus/gen_vectors.py"), "--emit-c"
            ], check=True, stdout=output)
        subprocess.run([
            os.environ.get("CXX", "g++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g",
            "-I", temp,
            str(root / "libraries/AP_ESCBase/tests/test_protocol.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)

        binary = Path(temp) / "test_update_session"
        subprocess.run([
            os.environ.get("CXX", "g++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g",
            str(root / "libraries/AP_ESCBase/tests/test_update_session.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)

        binary = Path(temp) / "test_update_transfer"
        subprocess.run([
            os.environ.get("CXX", "g++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g",
            str(root / "libraries/AP_ESCBase/tests/test_update_transfer.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)

        binary = Path(temp) / "test_provisioning"
        subprocess.run([
            os.environ.get("CXX", "g++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g",
            "-I", temp,
            str(root / "libraries/AP_ESCBase/tests/test_provisioning.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
