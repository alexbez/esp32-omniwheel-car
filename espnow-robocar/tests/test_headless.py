import configparser
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class HeadlessReceiverTests(unittest.TestCase):
    def test_receiver_has_no_display_code_or_dependencies(self):
        config = configparser.ConfigParser(interpolation=None)
        config.read(ROOT / "platformio.ini")
        self.assertNotIn("lib_deps", config["env:wrover_car"])
        self.assertNotIn("lib_deps", config["env:encoder_verify"])
        self.assertFalse((ROOT / "include/Oled.h").exists())
        for path in (ROOT / "src/car.cpp", ROOT / "src/encoder_verify.cpp",
                     ROOT / "src/Radio.cpp", ROOT / "include/Config.h"):
            self.assertNotRegex(path.read_text(), r"Adafruit|SSD1306|kOled|Wire\.|Oled")
        self.assertIn("+<Radio.cpp>", config["env:encoder_verify"]["build_src_filter"])

    def test_both_receiver_modes_send_telemetry_and_bench_ignores_radio_commands(self):
        driving = (ROOT / "src/car.cpp").read_text()
        bench = (ROOT / "src/encoder_verify.cpp").read_text()
        bridge = (ROOT / "src/bridge.cpp").read_text()
        self.assertIn("frame.counts[i]", driving)
        self.assertIn("frame.uptimeMs", driving)
        self.assertIn("wire::BenchTelemetry", bench)
        self.assertIn("radio.send(", bench)
        self.assertIn("radio.pop(ignored)", bench)
        self.assertNotRegex(bench, r"wire::Command|receiver\.receive")
        self.assertIn("car.counts[i]", bridge)
        self.assertIn("displayBench(now)", bridge)
        self.assertIn("!benchFeedback.fresh(now)", bridge)
