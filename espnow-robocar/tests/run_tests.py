#!/usr/bin/env python3
"""Run portable C++ and Python controller/verification tests without an ESP32."""

from pathlib import Path
import os
import shlex
import subprocess
import sys
import tempfile
import runpy

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="robocar-tests-") as directory:
    # Isolated, ephemeral test credentials: never read or replace a user's
    # actual PrivateLinkConfig.h when compiling host mocks.
    provision = runpy.run_path(str(root / "tools" / "provision_link.py"))
    private = Path(directory) / "TestLinkConfig.h"
    provision["provision"](private, bytes([2, 0, 0, 0, 0, 1]),
                           bytes([2, 0, 0, 0, 0, 2]))
    for source in ("test_control.cpp", "test_encoder_verification.cpp",
                   "test_link.cpp", "test_radio.cpp", "test_telemetry.cpp",
                   "test_status_led.cpp"):
        binary = Path(directory) / Path(source).stem
        extra = [str(root / "src" / "Radio.cpp")] if source == "test_radio.cpp" else []
        subprocess.run(
            [
                *shlex.split(os.environ.get("CXX", "c++")),
                "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-fsanitize=address,undefined",
                f'-DROBOCAR_LINK_CONFIG_HEADER="{private}"',
                "-I", str(root / "include"),
                "-I", str(root / "tests" / "stubs"),
                str(root / "tests" / source),
                *extra,
                "-o", str(binary),
            ],
            check=True,
        )
        subprocess.run([str(binary)], check=True)

subprocess.run(
    [sys.executable, "-m", "unittest", "discover", "-s", str(root / "tests"),
     "-p", "test_*.py"],
    check=True,
)
