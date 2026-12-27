import argparse
import contextlib
import importlib.util
import io
import os
from pathlib import Path
import stat
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("provision_link", ROOT / "tools/provision_link.py")
provision = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(provision)


class ProvisionTests(unittest.TestCase):
    def test_mac_validation(self):
        self.assertEqual(provision.mac("02:00:00:00:00:01"), bytes([2, 0, 0, 0, 0, 1]))
        for invalid in ("", "00:00:00:00:00:00", "FF:FF:FF:FF:FF:FF",
                        "01:00:00:00:00:01", "02:00:00:00:00", "garbage"):
            with self.subTest(invalid=invalid):
                with self.assertRaises(argparse.ArgumentTypeError):
                    provision.mac(invalid)

    def test_exclusive_private_creation_and_no_key_output(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "PrivateLinkConfig.h"
            bridge = provision.mac("02:00:00:00:00:01")
            car = provision.mac("02:00:00:00:00:02")
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                provision.provision(path, bridge, car)
            self.assertEqual(output.getvalue(), "")
            if os.name != "nt":
                self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)
            initial = path.read_bytes()
            self.assertIn(b"namespace private_link", initial)
            for name in (b"kBridgeMac[6]", b"kCarMac[6]", b"kPmk[16]", b"kLmk[16]"):
                self.assertIn(name, initial)
            with self.assertRaises(FileExistsError):
                provision.provision(path, bridge, car)
            self.assertEqual(path.read_bytes(), initial)

    def test_duplicate_boards_refused_without_creating_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "PrivateLinkConfig.h"
            mac = provision.mac("02:00:00:00:00:01")
            with self.assertRaises(ValueError):
                provision.provision(path, mac, mac)
            self.assertFalse(path.exists())
