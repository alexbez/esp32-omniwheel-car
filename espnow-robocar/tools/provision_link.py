#!/usr/bin/env python3
"""Provision both known Wi-Fi STA MACs and fresh native ESP-NOW keys locally."""

import argparse
import os
from pathlib import Path
import re
import secrets


def mac(value):
    if not re.fullmatch(r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}", value):
        raise argparse.ArgumentTypeError("expected six colon-separated hex bytes")
    address = bytes.fromhex(value.replace(":", ""))
    if not any(address) or address[0] & 1:
        raise argparse.ArgumentTypeError("expected a nonzero unicast Wi-Fi STA MAC")
    return address


def provision(path, bridge, car):
    if bridge == car:
        raise ValueError("bridge and car STA MACs must differ")
    # Exclusive creation prevents accidental key replacement/desynchronization.
    # Keys are generated in-process and written privately, never printed or
    # passed in command-line arguments. No production secrets are in this repo.
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(descriptor, "w") as stream:
        stream.write("#pragma once\n#include <cstdint>\nnamespace private_link {\n")
        for name, value in (
            ("kBridgeMac", bridge), ("kCarMac", car),
            ("kPmk", secrets.token_bytes(16)), ("kLmk", secrets.token_bytes(16)),
        ):
            numbers = ", ".join(f"0x{byte:02X}" for byte in value)
            stream.write(f"constexpr uint8_t {name}[{len(value)}] = {{{numbers}}};\n")
        stream.write("}  // namespace private_link\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bridge", required=True, type=mac, help="T-Display Wi-Fi STA MAC")
    parser.add_argument("--car", required=True, type=mac, help="WROVER Wi-Fi STA MAC")
    args = parser.parse_args(argv)
    path = Path(__file__).resolve().parents[1] / "include" / "PrivateLinkConfig.h"
    try:
        provision(path, args.bridge, args.car)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Provisioning refused: {exc}\n")
    print(f"Created private configuration: {path}. Rebuild and upload BOTH boards.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
