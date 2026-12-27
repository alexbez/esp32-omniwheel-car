#!/usr/bin/env python3
"""Run portable C++ and Python controller/verification tests without an ESP32."""

from pathlib import Path
import os
import shlex
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="robocar-tests-") as directory:
    for source in ("test_control.cpp", "test_encoder_verification.cpp", "test_oled.cpp",
                   "test_status_led.cpp"):
        binary = Path(directory) / Path(source).stem
        subprocess.run(
            [
                *shlex.split(os.environ.get("CXX", "c++")),
                "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-fsanitize=address,undefined",
                "-I", str(root / "include"),
                "-I", str(root / "tests" / "stubs"),
                str(root / "tests" / source),
                "-o", str(binary),
            ],
            check=True,
        )
        subprocess.run([str(binary)], check=True)

subprocess.run(
    [sys.executable, "-m", "unittest", "discover", "-s", str(root / "tests"),
     "-p", "test_encoder_verify_host.py"],
    check=True,
)
