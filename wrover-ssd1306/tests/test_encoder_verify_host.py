#!/usr/bin/env python3
"""Host-only tests. No pyserial, real port, firmware upload, or hardware needed."""

import contextlib
import csv
import importlib.util
import io
import json
from pathlib import Path
import queue
import tempfile
import threading
import time
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "encoder_verify", ROOT / "tools" / "encoder_verify.py")
host = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(host)


def hello(**changes):
    frame = {"type": "hello", "protocol": 1, "powered": True, "index": True,
             "expected_cpr": 1133, "encoder_pulses": 11}
    return {**frame, **changes}


def status(**changes):
    frame = {"type": "status", "state": "idle", "wheel": "-",
             "counts": [0, 0, 0, 0], "duty": 0.0, "fault": "", "index_edges": 0}
    return {**frame, **changes}


def result(direction=1, cpr=1133.0, mode="indexed", **changes):
    turns = 10
    delta = round(cpr * turns) * direction
    cpr = abs(delta) / turns
    frame = {"type": "result", "mode": mode, "wheel": "FL",
             "command_direction": direction if mode == "indexed" else 0,
             "direction": direction, "turns": turns, "delta": delta,
             "cpr": cpr, "error_pct": (cpr - 1133) / 1133 * 100,
             "ratio_inferred": cpr / 11, "status": "PASS",
             "reference": "output_index" if mode == "indexed" else "manual_output_turns",
             "ratio_status": "INFERRED_ASSUMING_11", "expected_cpr": 1133}
    return {**frame, **changes}


class FakeSerial:
    """Serial transport simulation with bounded read time and periodic status."""

    def __init__(self, port=None, baudrate=None, timeout=0.01,
                 write_timeout=None, capabilities=None, respond=True):
        self.timeout = timeout
        self.incoming = queue.Queue()
        self.pending = bytearray()
        self.writes = []
        self.closed = False
        self.disconnected = False
        self.capabilities = capabilities or hello()
        self.respond = respond
        self.telemetry = True
        self.last_status = 0.0
        self.current_status = status()
        self.manual_count = 0
        self.callback = None

    def emit(self, frame):
        self.incoming.put(json.dumps(frame).encode("ascii") + b"\n")

    def write(self, data):
        text = data.decode("ascii").strip()
        self.writes.append((time.monotonic(), text))
        if self.disconnected:
            raise OSError("device disconnected")
        if self.callback:
            self.callback(text)
        if self.respond:
            fields = text.split()
            command = fields[0]
            if command == "HELLO":
                self.emit(self.capabilities)
            elif command in host.ACKS:
                self.emit({"type": "ack", "command": command})
                if command == "MANUAL":
                    self.current_status = status(state="manual", wheel=fields[1])
                elif command == "END":
                    self.manual_count += 1
                    self.emit(result(mode="manual",
                                     direction=1 if self.manual_count % 2 else -1))
                    self.current_status = status(state="complete", wheel="FL")
                elif command == "RUN":
                    self.emit(result(direction=int(fields[2]), wheel=fields[1],
                                     turns=int(fields[4])))
                    self.current_status = status(state="complete", wheel=fields[1])
        return len(data)

    def read(self, size):
        if self.disconnected:
            raise OSError("device disconnected")
        if not self.pending:
            try:
                self.pending.extend(self.incoming.get(timeout=self.timeout))
            except queue.Empty:
                if self.telemetry and time.monotonic() - self.last_status >= 0.025:
                    self.last_status = time.monotonic()
                    self.pending.extend(json.dumps(self.current_status).encode() + b"\n")
        data = bytes(self.pending[:size])
        del self.pending[:size]
        return data

    def close(self):
        self.closed = True

    def commands(self):
        return [text for _, text in self.writes]


class ParserTests(unittest.TestCase):
    def test_valid_roundtrip_all_types(self):
        frames = [hello(), status(), status(edges=[0, 1, 2, 2 ** 32 - 1]),
                  result(duration_ms=10000, reference_rpm=60),
                  result(-1, mode="manual"),
                  {"type": "ack", "command": "END"},
                  {"type": "abort", "reason": "button released"}]
        for frame in frames:
            with self.subTest(frame=frame):
                self.assertEqual(host.parse_frame(json.dumps(frame).encode()), frame)

    def test_invalid_nonfinite_truncated_and_wrong_types(self):
        invalid = [b"", b"{", b"[]", b"null", b"\xff",
                   b'{"type":"status","duty":NaN}',
                   json.dumps(status(duty=float("inf"))).encode(),
                   json.dumps(status(duty=1e300)).replace("1e+300", "1e400").encode(),
                   json.dumps(status(counts=[True, 0, 0, 0])).encode(),
                   json.dumps(status(counts=[1, 2])).encode(),
                   json.dumps(status(counts=[2 ** 31, 0, 0, 0])).encode(),
                   json.dumps(status(edges=[-1, 0, 0, 0])).encode(),
                   json.dumps(status(edges=[0, 0, 0, True])).encode(),
                   json.dumps(status(state=[])).encode(),
                   b'{"type":"hello","type":"hello"}',
                   json.dumps(hello(protocol=True)).encode(),
                   json.dumps(result(turns=0)).encode(),
                   json.dumps(result(delta=1.0)).encode(),
                   json.dumps(result(command_direction=True)).encode(),
                   json.dumps({"type": "ack", "command": []}).encode(),
                   json.dumps({"type": "mystery"}).encode(),
                   b"{" + b" " * host.MAX_FRAME,
                   b"[" * 1100 + b"]" * 1100]
        for raw in invalid:
            with self.subTest(raw=raw[:100]):
                with self.assertRaises(host.VerificationError):
                    host.parse_frame(raw)

    def test_fragmented_frames_and_truncation_deadline(self):
        decoder = host.LineDecoder(frame_timeout=0.1)
        self.assertEqual(decoder.feed(b'{"type":', 0), [])
        self.assertEqual(decoder.feed(b'"ack","command":"END"}\r\n\n', 0.05),
                         [b'{"type":"ack","command":"END"}'])
        decoder.feed(b"{", 0.1)
        with self.assertRaisesRegex(host.VerificationError, "truncated"):
            decoder.feed(b"", 0.21)

    def test_overlong_partial_frame_is_bounded(self):
        decoder = host.LineDecoder()
        with self.assertRaisesRegex(host.VerificationError, "size"):
            decoder.feed(b"x" * (host.MAX_FRAME + 1), 0)
        self.assertLessEqual(len(decoder.buffer), host.MAX_FRAME + 1)


    def test_late_complete_frame_still_rejected(self):
        decoder = host.LineDecoder(frame_timeout=0.1)
        decoder.feed(b"{", 0)
        with self.assertRaisesRegex(host.VerificationError, "truncated"):
            decoder.feed(b"}\n", 0.2)


class SessionTests(unittest.TestCase):
    def open_session(self, fake=None, **kwargs):
        fake = fake or FakeSerial()
        session = host.SerialSession("SIMULATED", serial_factory=lambda **_: fake,
                                     **kwargs)
        self.addCleanup(session.close)
        session.start()
        return session, fake

    def wait_error(self, session, pattern):
        self.assertTrue(session.finished.wait(1.5))
        with self.assertRaisesRegex(host.VerificationError, pattern):
            session.check()

    def test_roundtrip_no_command_replay_and_stop_on_close(self):
        session, fake = self.open_session()
        session.command("CONFIRM BENCH")
        session.command("RUN FL 1 20 10")
        self.assertEqual(session.wait_for("result")["delta"], 11330)
        session.close()
        self.assertEqual(fake.commands().count("RUN FL 1 20 10"), 1)
        self.assertEqual(fake.commands().count("CONFIRM BENCH"), 1)
        self.assertEqual(fake.commands()[-1], "STOP")
        self.assertTrue(fake.closed)

    def test_heartbeat_continues_during_operator_wait(self):
        session, fake = self.open_session()

        def slow_input(_):
            time.sleep(0.32)
            return "confirmed"

        self.assertEqual(host.operator_input(session, "", slow_input), "confirmed")
        times = [stamp for stamp, command in fake.writes if command == "HB"]
        self.assertGreaterEqual(len(times), 5)
        self.assertLess(max(b - a for a, b in zip(times, times[1:])), 0.1)
        self.assertGreater(len(session.snapshot()), 1)

    def test_disconnect_stops_and_unblocks_wait(self):
        session, fake = self.open_session()
        fake.disconnected = True
        self.wait_error(session, "disconnected")
        self.assertIn("STOP", fake.commands())

    def test_reappearing_hello_is_reset_not_new_session(self):
        session, fake = self.open_session()
        session.command("RUN FL 1 20 10")
        session.wait_for("result")
        fake.emit(hello())
        self.wait_error(session, "reset")
        self.assertEqual(fake.commands().count("RUN FL 1 20 10"), 1)
        self.assertEqual(fake.commands()[-1], "STOP")

    def test_boot_text_after_handshake_is_failure(self):
        session, fake = self.open_session()
        fake.incoming.put(b"rst:0x1 (POWERON_RESET)\n")
        self.wait_error(session, "possible reset")

    def test_boot_text_before_handshake_allowed(self):
        fake = FakeSerial()
        fake.incoming.put(b"ESP32 boot ROM\n")
        session, _ = self.open_session(fake)
        self.assertEqual(session.boot_lines, ["ESP32 boot ROM"])

    def test_boot_hello_and_query_hello_initial_pair_allowed(self):
        fake = FakeSerial()
        fake.emit(hello())
        session, _ = self.open_session(fake)
        self.assertEqual(session.hello, hello())
        self.assertIsNone(session.error)

    def test_signed_count_wrap_is_failure(self):
        session, fake = self.open_session()
        fake.emit(status(counts=[2 ** 31 - 1, 0, 0, 0]))
        fake.emit(status(counts=[-(2 ** 31), 0, 0, 0]))
        self.wait_error(session, "wrap")

    def test_malformed_host_commands_never_written(self):
        session, fake = self.open_session()
        for command in ("", "RUN FL 1 26 10", "RUN FL 0 20 10",
                        "RUN FL 1 20 51", "RUN XX 1 20 10", "CONFIRM",
                        "RUN FL 1 20 10\nRUN FR 1 20 10", "MANUAL FL",
                        "MANUAL FL 1.5", "MANUAL FL 0", "STOP extra"):
            with self.subTest(command=command):
                with self.assertRaises(host.VerificationError):
                    session.command(command)
                self.assertNotIn(command, fake.commands())

    def test_abort_and_fault_are_not_success(self):
        for frame in ({"type": "abort", "reason": "GPIO0 released"},
                      status(state="fault", fault="no index")):
            with self.subTest(frame=frame):
                session, fake = self.open_session()
                fake.emit(frame)
                self.wait_error(session, "abort|fault")

    def test_status_loss_timeout(self):
        session, fake = self.open_session(link_timeout=0.1)
        fake.telemetry = False
        self.wait_error(session, "timeout")

    def test_missing_handshake(self):
        fake = FakeSerial(respond=False)
        fake.telemetry = False
        session = host.SerialSession("SIMULATED", serial_factory=lambda **_: fake,
                                     handshake_timeout=0.08)
        self.addCleanup(session.close)
        with self.assertRaisesRegex(host.VerificationError, "handshake"):
            session.start()
        self.assertIn("STOP", fake.commands())

    def test_bad_frame_stops(self):
        session, fake = self.open_session()
        fake.incoming.put(b'{"type":"status","duty":NaN}\n')
        self.wait_error(session, "finite")

    def test_input_wait_detects_disconnect_without_enter(self):
        session, fake = self.open_session()
        release = threading.Event()
        self.addCleanup(release.set)

        def blocked_input(_):
            fake.disconnected = True
            release.wait(1)
            return ""

        started = time.monotonic()
        with self.assertRaisesRegex(host.VerificationError, "disconnected"):
            host.operator_input(session, "", blocked_input)
        self.assertLess(time.monotonic() - started, 0.5)

    def test_wait_stable_requires_new_status_samples(self):
        session, fake = self.open_session()
        sample = host.wait_stable(session, seconds=0.08, timeout=0.5)
        self.assertEqual(sample["counts"], [0, 0, 0, 0])
        fake.telemetry = False
        with self.assertRaisesRegex(host.VerificationError, "settle"):
            host.wait_stable(session, seconds=0.08, timeout=0.15)


    def test_wait_stable_rejects_canceled_raw_edge_jitter(self):
        session, fake = self.open_session()
        original_read = fake.read
        edges = 0

        def jitter(size):
            nonlocal edges
            edges += 2
            fake.current_status = status(edges=[edges, 0, 0, 0])
            return original_read(size)

        fake.read = jitter
        with self.assertRaisesRegex(host.VerificationError, "settle"):
            host.wait_stable(session, seconds=0.08, timeout=0.18)

    @unittest.skipIf(host.os.name == "nt", "POSIX terminal select path")
    def test_real_stdin_path_checks_session_and_eof(self):
        session = mock.Mock()
        with mock.patch.object(host.sys, "stdin", io.StringIO("hello\n")), \
                mock.patch.object(host.select, "select", return_value=([1], [], [])), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(host.operator_input(session, "prompt"), "hello")
            with self.assertRaisesRegex(host.VerificationError, "input"):
                host.operator_input(session, "prompt")
        self.assertGreaterEqual(session.check.call_count, 4)


class ReportingTests(unittest.TestCase):
    def evaluated(self, direction=1, cpr=1133, duty=20, mode="indexed"):
        item = host.evaluate_result(result(direction=direction, cpr=cpr, mode=mode))
        return {**item, "requested_direction": direction, "duty_pct": duty}

    def test_expected_cpr_and_inferred_ratio(self):
        item = self.evaluated()
        self.assertEqual(item["host_status"], "PASS")
        self.assertEqual(item["host_ratio_inferred_assuming_11"], 103)
        self.assertEqual(self.evaluated(cpr=1140)["host_status"], "FAIL")
        inconsistent = host.evaluate_result(result(cpr=1))
        self.assertEqual(inconsistent["host_status"], "FAIL")
        reversed_feedback = host.evaluate_result(result(command_direction=-1))
        self.assertEqual(reversed_feedback["host_status"], "FAIL")

    def test_unknown_reference_and_null_measurement_never_pass(self):
        for change in ({"reference": "motor_estimate"},
                       {"reference": "manual_output_turns"},
                       {"cpr": None}, {"ratio_status": "NOT_MEASURED"},
                       {"status": "NOT_MEASURED"}):
            item = host.evaluate_result({**result(), **change})
            self.assertEqual(item["host_status"], "NOT_MEASURED")
            self.assertNotIn("host_cpr", item)

    def test_repeatability_cross_direction_and_speed(self):
        items = [self.evaluated(direction, duty=duty)
                 for duty in (20, 25) for direction in (1, -1) for _ in range(3)]
        summary = host.summarize(items)["FL"]
        self.assertEqual(summary["status"], "PASS")
        self.assertEqual(len(summary["repeatability"]), 4)
        # Every individual expected-CPR error is <0.5%, but spread is >0.5%.
        items[0] = self.evaluated(cpr=1129)
        items[1] = self.evaluated(cpr=1137)
        summary = host.summarize(items)["FL"]
        self.assertEqual(summary["repeatability"]["1@20"]["status"], "FAIL")
        self.assertEqual(summary["cross_direction_speed_status"], "FAIL")
        self.assertEqual(summary["status"], "FAIL")

    def test_single_trial_repeatability_not_measured(self):
        summary = host.summarize([self.evaluated(), self.evaluated(-1)])["FL"]
        self.assertEqual(summary["status"], "NOT_MEASURED")
        passive = [self.evaluated(mode="manual"),
                   self.evaluated(-1, mode="manual")]
        self.assertEqual(host.summarize(passive)["FL"]["status"], "PASS")
        self.assertEqual(host.summarize(passive)["FL"]["repeatability"]["1@20"]["status"],
                         "NOT_MEASURED")

    def test_shared_calibration_cross_wheel_spread(self):
        items = [self.evaluated(), {**self.evaluated(), "wheel": "FR"}]
        self.assertEqual(host.shared_calibration(items, ("FL", "FR"))["status"], "PASS")
        items[0] = self.evaluated(cpr=1129)
        items[1] = {**self.evaluated(cpr=1137), "wheel": "FR"}
        self.assertEqual(host.shared_calibration(items, ("FL", "FR"))["status"], "FAIL")
        self.assertEqual(host.shared_calibration(items[:1], ("FL",))["status"],
                         "NOT_MEASURED")

    def test_manual_wrong_sign_fails_even_if_cpr_matches(self):
        session = mock.Mock()
        session.wait_for.return_value = result(mode="manual", direction=-1)
        report = {"results": []}
        with contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(host.VerificationError, "polarity"):
                host._accept_result(session, report, "FL", 1, 10, "manual")
        self.assertEqual(report["results"][0]["host_status"], "FAIL")

    def test_manual_zero_count_preserves_not_measured(self):
        session = mock.Mock()
        session.wait_for.return_value = {
            **result(mode="manual", direction=0),
            "cpr": None, "error_pct": None, "ratio_inferred": None,
            "status": "NOT_MEASURED", "ratio_status": "NOT_MEASURED"}
        report = {"results": []}
        with contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(host.VerificationError, "NOT_MEASURED"):
                host._accept_result(session, report, "FL", 1, 10, "manual")
        self.assertEqual(report["results"][0]["host_status"], "NOT_MEASURED")

    def test_csv_json_reports_and_refuse_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            prefix = Path(directory) / "run"
            report = {"results": [self.evaluated()], "status": "PASS"}
            capture = {**status(edges=[1, 2, 3, 4]), "host_monotonic": 123.5}
            path = host.write_reports(prefix, report, [capture])
            self.assertEqual(json.loads(path.read_text())["status"], "PASS")
            with Path(str(prefix) + "_status.csv").open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(rows[0]["FL"], "0")
            self.assertEqual(rows[0]["FL_edges"], "1")
            self.assertEqual(rows[0]["host_monotonic"], "123.5")
            self.assertEqual(len(list(Path(directory).glob("*.md"))), 0)
            with self.assertRaises(FileExistsError):
                host.write_reports(prefix, report, [capture])


class RunnerTests(unittest.TestCase):
    def invoke(self, fake, args=(), input_fn=lambda _: "", patches=()):
        with tempfile.TemporaryDirectory() as directory, \
                contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()), \
                contextlib.ExitStack() as stack:
            for patch in patches:
                stack.enter_context(patch)
            prefix = Path(directory) / "run"
            code = host.main(["--port", "SIMULATED", "--wheel", "FL",
                              "--output-prefix", str(prefix), *args],
                             serial_factory=lambda **_: fake, input_fn=input_fn)
            report = json.loads(Path(str(prefix) + ".json").read_text())
            return code, report

    def test_indexed_roundtrip_six_individually_authorized_trials(self):
        fake = FakeSerial()
        responses = iter(["CONFIRM BENCH", "REFERENCE FL", "DIRECTION VERIFIED"]
                         + ["RUN FL", "DIRECTION VERIFIED"] * 6)
        code, report = self.invoke(
            fake, ("--mode", "indexed"), lambda _: next(responses),
            patches=[mock.patch.object(host, "wait_stable", return_value=status())])
        self.assertEqual(code, 0)
        self.assertEqual(report["status"], "PASS")
        self.assertEqual(len(report["results"]), 6)
        commands = fake.commands()
        self.assertEqual(commands.count("CONFIRM BENCH"), 1)
        self.assertEqual(sum(c.startswith("RUN ") for c in commands), 6)
        self.assertEqual(commands[-1], "STOP")

    def test_capability_refusal_no_confirm_or_motion(self):
        for capabilities in (hello(powered=False), hello(index=False)):
            with self.subTest(capabilities=capabilities):
                fake = FakeSerial(capabilities=capabilities)
                code, report = self.invoke(fake, ("--mode", "indexed"))
                self.assertEqual(code, 1)
                self.assertEqual(report["status"], "FAIL")
                self.assertNotIn("CONFIRM BENCH", fake.commands())
                self.assertFalse(any(c.startswith("RUN ") for c in fake.commands()))
                self.assertEqual(fake.commands()[-1], "STOP")

    def test_explicit_confirmation_required_before_session_confirm(self):
        fake = FakeSerial()
        code, _ = self.invoke(fake, ("--mode", "indexed"), lambda _: "yes")
        self.assertEqual(code, 1)
        self.assertNotIn("CONFIRM BENCH", fake.commands())
        self.assertEqual(fake.commands()[-1], "STOP")

    def test_keyboard_interrupt_stops_and_reports_failure(self):
        fake = FakeSerial()

        def interrupt(_):
            raise KeyboardInterrupt()

        code, report = self.invoke(fake, input_fn=interrupt)
        self.assertEqual(code, 1)
        self.assertEqual(report["execution_status"], "ABORTED")
        self.assertIn("interrupted", report["failures"])
        self.assertEqual(fake.commands()[-1], "STOP")

    def test_abort_during_trial_is_not_measured_and_never_retried(self):
        fake = FakeSerial()

        def abort(command):
            if command.startswith("RUN "):
                fake.emit({"type": "abort", "reason": "GPIO0 released"})

        fake.callback = abort
        responses = iter(["CONFIRM BENCH", "REFERENCE FL", "DIRECTION VERIFIED", "RUN FL"])
        code, report = self.invoke(
            fake, ("--mode", "indexed"), lambda _: next(responses),
            patches=[mock.patch.object(host, "wait_stable", return_value=status())])
        self.assertEqual(code, 1)
        self.assertEqual(report["unmeasured_trials"][0]["status"], "NOT_MEASURED")
        self.assertEqual(sum(c.startswith("RUN ") for c in fake.commands()), 1)
        self.assertEqual(fake.commands()[-1], "STOP")

    def test_passive_roundtrip_no_power_authorization(self):
        fake = FakeSerial()
        responses = iter(["PASSIVE SAFE", "", "", "", "DIRECTION VERIFIED",
                          "", "", "DIRECTION VERIFIED"])
        code, report = self.invoke(
            fake, ("--idle-seconds", "0.12"), lambda _: next(responses),
            patches=[mock.patch.object(host, "wait_stable", return_value=status())])
        self.assertEqual(code, 0)
        self.assertEqual(report["idle_noise"]["status"], "PASS")
        self.assertEqual(len(report["results"]), 2)
        self.assertNotIn("CONFIRM BENCH", fake.commands())
        self.assertFalse(any(c.startswith("RUN ") for c in fake.commands()))

    def test_passive_real_stability_guards_roundtrip(self):
        fake = FakeSerial()
        responses = iter(["PASSIVE SAFE", "", "", "", "DIRECTION VERIFIED",
                          "", "", "DIRECTION VERIFIED"])
        code, report = self.invoke(fake, ("--idle-seconds", "0.12"),
                                   lambda _: next(responses))
        self.assertEqual(code, 0)
        self.assertEqual(report["execution_status"], "COMPLETE")
        self.assertTrue(all(r["physical_direction_verified"] for r in report["results"]))
        for command in ("MANUAL FL 10", "END"):
            stamps = [stamp for stamp, text in fake.writes if text == command]
            self.assertEqual(len(stamps), 2)
        heartbeat_times = [stamp for stamp, text in fake.writes if text == "HB"]
        self.assertLess(max(b - a for a, b in zip(heartbeat_times, heartbeat_times[1:])),
                        0.1)

    def test_indexed_real_cli_refuses_noninteractive_authorization(self):
        with tempfile.TemporaryDirectory() as directory, \
                mock.patch.object(host.sys.stdin, "isatty", return_value=False), \
                contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()):
            factory = mock.Mock()
            code = host.main(["--port", "SIMULATED", "--mode", "indexed",
                              "--output-dir", directory], serial_factory=factory)
            self.assertEqual(code, 1)
            factory.assert_not_called()
            path = next(Path(directory).glob("*.json"))
            self.assertIn("interactive terminal", json.loads(path.read_text())["failures"][0])

    def test_passive_idle_canceled_jitter_detected_from_raw_edges(self):
        fake = FakeSerial()
        fake.current_status = status(edges=[0, 0, 0, 0])
        responses = iter(["PASSIVE SAFE", ""])

        def jitter(session, seconds):
            with session.lock:
                session.statuses.extend([
                    {**status(edges=[0, 0, 0, 0]), "host_monotonic": 100},
                    {**status(edges=[2, 0, 0, 0]), "host_monotonic": 101}])

        code, report = self.invoke(
            fake, input_fn=lambda _: next(responses),
            patches=[mock.patch.object(host, "_wait_seconds", side_effect=jitter)])
        self.assertEqual(code, 1)
        self.assertEqual(report["idle_noise"]["count_spans"], [0, 0, 0, 0])
        self.assertEqual(report["idle_noise"]["raw_edge_spans"], [2, 0, 0, 0])
        self.assertEqual(report["idle_noise"]["status"], "FAIL")
        self.assertFalse(any(c.startswith("MANUAL ") for c in fake.commands()))

    def test_cli_defaults_and_limits(self):
        parser = host.argument_parser()
        args = parser.parse_args(["--port", "SIMULATED"])
        self.assertEqual((args.turns, args.trials, args.duties), (10, 3, [20]))
        self.assertEqual(args.idle_seconds, 30)
        self.assertEqual(parser.parse_args(["--port", "SIMULATED", "--duties",
                                           "20,25"]).duties, [20, 25])
        invalid = [[], ["--turns", "0"], ["--turns", "51"], ["--turns", "1.5"],
                   ["--duties", "26"], ["--duties", "0"], ["--duties", "20,20"],
                   ["--duties", "20,"], ["--duties", "20.0"],
                   ["--idle-seconds", "NaN"], ["--trial-timeout", "inf"],
                   ["--wheel", "XX"]]
        for argv in invalid:
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    parser.parse_args((["--port", "SIMULATED"] if argv else []) + argv)


if __name__ == "__main__":
    unittest.main()
