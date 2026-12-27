#!/usr/bin/env python3
"""Compile and run portable controller tests without an ESP32 or extra packages."""

from pathlib import Path
import os
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="robocar-tests-") as directory:
    binary = Path(directory) / "control_tests"
    subprocess.run(
        [
            *shlex.split(os.environ.get("CXX", "c++")),
            "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
            "-fsanitize=address,undefined",
            "-I", str(root / "include"),
            str(root / "tests" / "test_control.cpp"),
            "-o", str(binary),
        ],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
