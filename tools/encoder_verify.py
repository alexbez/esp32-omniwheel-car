#!/usr/bin/env python3
"""Interactive bench encoder measurements; never substitutes for a physical stop.

Install pyserial only for real serial use. Reports infer gearbox ratio ONLY
assuming 11 encoder A cycles per motor revolution. No motion commands are
retried or replayed. A dedicated thread owns serial I/O, including heartbeats.
"""

import argparse
import csv
import datetime
import json
import math
import os
from pathlib import Path
import queue
import select
import sys
import threading
import time


WHEELS = ("FL", "FR", "RL", "RR")
STATES = {"idle", "manual", "wait_release", "wait_press", "running",
          "complete", "fault"}
ACKS = {"CONFIRM", "MANUAL", "RUN", "RESET", "STOP", "END"}
EXPECTED_CPR = 1133
ENCODER_PULSES = 11
MAX_FRAME = 4096
MAX_CAPTURES = 100000
TOLERANCE_PCT = 0.5


class VerificationError(Exception):
    """A protocol, measurement, operator, or communication failure."""


def _integer(value):
    return type(value) is int


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _finite_tree(value):
    if isinstance(value, float) and not math.isfinite(value):
        return False
    if isinstance(value, list):
        return all(_finite_tree(v) for v in value)
    if isinstance(value, dict):
        return all(_finite_tree(v) for v in value.values())
    return True


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise VerificationError("duplicate JSON key")
        result[key] = value
    return result


def _parse_frame(raw):
    """Validate a complete JSON line. Boot text is handled by SerialSession."""
    if len(raw) > MAX_FRAME:
        raise VerificationError("serial frame exceeds size limit")
    try:
        text = raw.decode("ascii") if isinstance(raw, bytes) else raw
        frame = json.loads(text, object_pairs_hook=_unique_object)
    except (ValueError, UnicodeError) as exc:
        raise VerificationError("invalid JSON/ASCII frame") from exc
    if not isinstance(frame, dict) or not _finite_tree(frame):
        raise VerificationError("frame must be an object with finite numbers")
    kind = frame.get("type")
    valid = False
    if kind == "hello":
        valid = (_integer(frame.get("protocol")) and frame["protocol"] == 1
                 and type(frame.get("powered")) is bool
                 and type(frame.get("index")) is bool
                 and _integer(frame.get("expected_cpr"))
                 and frame["expected_cpr"] == EXPECTED_CPR
                 and _integer(frame.get("encoder_pulses"))
                 and frame["encoder_pulses"] == ENCODER_PULSES)
    elif kind == "ack":
        valid = frame.get("command") in ACKS
    elif kind == "abort":
        valid = isinstance(frame.get("reason"), str) and bool(frame["reason"])
    elif kind == "status":
        counts = frame.get("counts")
        valid = (frame.get("state") in STATES
                 and frame.get("wheel") in (*WHEELS, "-")
                 and isinstance(counts, list) and len(counts) == 4
                 and all(_integer(c) and -(2 ** 31) <= c < 2 ** 31 for c in counts)
                 and ("edges" not in frame or
                      (isinstance(frame["edges"], list) and len(frame["edges"]) == 4
                       and all(_integer(c) and 0 <= c < 2 ** 32
                               for c in frame["edges"])))
                 and _number(frame.get("duty"))
                 and isinstance(frame.get("fault"), str)
                 and _integer(frame.get("index_edges"))
                 and frame["index_edges"] >= 0)
    elif kind == "result":
        valid = (frame.get("mode") in ("manual", "indexed")
                 and frame.get("wheel") in WHEELS
                 and _integer(frame.get("command_direction"))
                 and frame["command_direction"] in (-1, 0, 1)
                 and _integer(frame.get("direction"))
                 and frame["direction"] in (-1, 0, 1)
                 and _integer(frame.get("turns"))
                 and 1 <= frame["turns"] <= 50
                 and _integer(frame.get("delta"))
                 and all(frame.get(k) is None or _number(frame.get(k))
                         for k in ("cpr", "error_pct", "ratio_inferred"))
                 and all(k in frame for k in
                         ("cpr", "error_pct", "ratio_inferred"))
                 and frame.get("status") in ("PASS", "FAIL", "NOT_MEASURED")
                 and isinstance(frame.get("reference"), str)
                 and frame.get("ratio_status") in
                 ("INFERRED_ASSUMING_11", "NOT_MEASURED")
                 and _integer(frame.get("expected_cpr"))
                 and frame["expected_cpr"] == EXPECTED_CPR)
    if not valid:
        raise VerificationError("unsupported or malformed %r frame" % kind)
    return frame


def parse_frame(raw):
    try:
        return _parse_frame(raw)
    except (TypeError, RecursionError, OverflowError) as exc:
        raise VerificationError("malformed or excessively nested serial frame") from exc


class LineDecoder:
    """Bounded incremental framing, including a deadline for truncated lines."""

    def __init__(self, frame_timeout=1.0):
        self.buffer = bytearray()
        self.started = None
        self.frame_timeout = frame_timeout

    def feed(self, data, now):
        self.check_timeout(now)
        lines = []
        for byte in data:
            if self.started is None:
                self.started = now
            if byte == 10:
                if self.buffer:
                    lines.append(bytes(self.buffer).rstrip(b"\r"))
                self.buffer.clear()
                self.started = None
            else:
                self.buffer.append(byte)
                if len(self.buffer) > MAX_FRAME:
                    raise VerificationError("serial frame exceeds size limit")
        self.check_timeout(now)
        return lines

    def check_timeout(self, now):
        if self.started is not None and now - self.started > self.frame_timeout:
            raise VerificationError("truncated serial frame timed out")


class SerialSession:
    """Single serial owner; foreground input and report writing cannot stall HB."""

    def __init__(self, port, serial_factory=None, heartbeat=0.05,
                 link_timeout=2.0, handshake_timeout=5.0):
        if not 0 < heartbeat <= 0.1:
            raise ValueError("heartbeat must be in (0, 0.1] seconds")
        if serial_factory is None:
            try:
                import serial
            except ImportError as exc:
                raise VerificationError("install pyserial to use a serial port") from exc
            serial_factory = serial.Serial
        self.serial = serial_factory(port=port, baudrate=115200,
                                     timeout=0.01, write_timeout=0.02)
        self.heartbeat = heartbeat
        self.link_timeout = link_timeout
        self.handshake_timeout = handshake_timeout
        self.events = queue.Queue(maxsize=128)
        self.commands = queue.Queue(maxsize=1)
        self.stopping = threading.Event()
        self.finished = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self.hello = None
        self.statuses = []
        self.boot_lines = []
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._io, name="encoder-serial",
                                       daemon=True)

    def start(self):
        self.thread.start()
        deadline = time.monotonic() + self.handshake_timeout + 0.5
        while not self.ready.wait(0.02):
            self.check()
            if time.monotonic() > deadline:
                raise VerificationError("capability handshake timed out")
        self.check()
        return self.hello

    def check(self):
        if self.error is not None:
            raise VerificationError(str(self.error))
        if self.finished.is_set() and not self.stopping.is_set():
            raise VerificationError("serial worker stopped")

    def _write(self, command):
        wire = (command + "\n").encode("ascii")
        if self.serial.write(wire) != len(wire):
            raise VerificationError("incomplete serial write")

    def _io(self):
        decoder = LineDecoder()
        started = last_rx = time.monotonic()
        next_hb = started
        first_hello = None
        hello_count = 0
        previous_counts = None
        last_hb = None
        try:
            self._write("HELLO")
            while not self.stopping.is_set():
                now = time.monotonic()
                if now >= next_hb:
                    if last_hb is not None and now - last_hb > 0.1:
                        raise VerificationError("host heartbeat deadline missed")
                    self._write("HB")
                    last_hb = time.monotonic()
                    next_hb = last_hb + self.heartbeat
                try:
                    command = self.commands.get_nowait()
                except queue.Empty:
                    command = None
                if command:
                    self._write(command)
                data = self.serial.read(256)
                now = time.monotonic()
                for raw in decoder.feed(data, now):
                    if not raw.lstrip().startswith(b"{"):
                        if self.hello is not None:
                            raise VerificationError("boot/non-JSON text after handshake: possible reset")
                        if len(self.boot_lines) < 20:
                            self.boot_lines.append(raw.decode("ascii", errors="replace"))
                        continue
                    frame = parse_frame(raw)
                    last_rx = now
                    kind = frame["type"]
                    if kind == "hello":
                        # Opening a port may reset an ESP32. A boot hello and
                        # the explicit query response can both be queued. Only
                        # allow that pair before handing the session to caller.
                        if (self.ready.is_set() or hello_count >= 2
                                or (self.hello is not None and frame != self.hello)):
                            raise VerificationError("device reset: hello reappeared")
                        self.hello = frame
                        hello_count += 1
                        if first_hello is None:
                            first_hello = now
                    elif self.hello is None:
                        # No operation can have been requested before capability query.
                        continue
                    elif kind == "status":
                        if previous_counts is not None and any(
                                abs(a - b) > 2 ** 31
                                for a, b in zip(previous_counts, frame["counts"])):
                            raise VerificationError("signed encoder count wrap/discontinuity")
                        previous_counts = frame["counts"]
                        with self.lock:
                            if len(self.statuses) >= MAX_CAPTURES:
                                raise VerificationError("status capture limit reached")
                            self.statuses.append({"host_monotonic": now, **frame})
                        if frame["state"] == "fault":
                            raise VerificationError("firmware fault: " + frame["fault"])
                    elif kind == "abort":
                        raise VerificationError("firmware abort: " + frame["reason"])
                    else:
                        try:
                            self.events.put_nowait(frame)
                        except queue.Full as exc:
                            raise VerificationError("unexpected response backlog") from exc
                decoder.check_timeout(now)
                if first_hello is not None and now - first_hello >= 0.2:
                    self.ready.set()
                if self.hello is None and now - started > self.handshake_timeout:
                    raise VerificationError("capability handshake timed out")
                if self.hello is not None and now - last_rx > self.link_timeout:
                    raise VerificationError("serial link/status timeout")
        except Exception as exc:
            self.error = exc
        finally:
            # Best effort only: a failed/disconnected port cannot guarantee STOP.
            try:
                self._write("STOP")
            except Exception:
                pass
            try:
                self.serial.close()
            except Exception:
                pass
            self.finished.set()

    def wait_for(self, kind, command=None, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check()
            try:
                frame = self.events.get(timeout=0.02)
            except queue.Empty:
                continue
            if frame["type"] != kind or (
                    command is not None and frame.get("command") != command):
                raise VerificationError("unexpected response while waiting for " + kind)
            return frame
        raise VerificationError("timed out waiting for " + (command or kind))

    def command(self, text, timeout=5.0):
        """Issue exactly one command and await its ACK; never auto-retry."""
        fields = text.split()
        valid = False
        if fields and "\n" not in text and "\r" not in text:
            name = fields[0]
            if name in ("STOP", "END", "RESET"):
                valid = len(fields) == 1
            elif name == "CONFIRM":
                valid = fields == ["CONFIRM", "BENCH"]
            elif name in ("MANUAL", "RUN"):
                try:
                    valid = (fields[1] in WHEELS
                             and len(fields) == (3 if name == "MANUAL" else 5)
                             and 1 <= int(fields[-1]) <= 50
                             and (name == "MANUAL"
                                  or (fields[2] in ("1", "+1", "-1")
                                      and 1 <= int(fields[3]) <= 25))
                             and all(s.lstrip("+-").isascii()
                                     and s.lstrip("+-").isdigit() for s in fields[2:]))
                except (ValueError, IndexError):
                    valid = False
        if not valid:
            raise VerificationError("unsupported host command")
        self.check()
        try:
            self.commands.put_nowait(text)
        except queue.Full as exc:
            raise VerificationError("command already pending") from exc
        return self.wait_for("ack", command=text.split()[0], timeout=timeout)

    def snapshot(self):
        with self.lock:
            return list(self.statuses)

    def close(self):
        self.stopping.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=1.0)
            if self.thread.is_alive() and self.error is None:
                self.error = VerificationError("serial worker failed to stop")
        else:
            self.serial.close()


def operator_input(session, prompt, input_fn=input):
    """Wait for the operator while continuing to notice serial faults."""
    if input_fn is input and os.name != "nt":
        # Avoid leaving a daemon blocked inside Python's real stdin buffer on
        # disconnect/exit. POSIX terminals deliver complete canonical lines.
        print(prompt, end="", flush=True)
        while True:
            session.check()
            readable, _, _ = select.select([sys.stdin], [], [], 0.02)
            if readable:
                line = sys.stdin.readline()
                session.check()
                if not line:
                    raise VerificationError("operator input unavailable/cancelled")
                return line.rstrip("\r\n")
    response = queue.Queue(maxsize=1)

    def read():
        try:
            response.put((True, input_fn(prompt)))
        except BaseException as exc:
            response.put((False, exc))

    threading.Thread(target=read, name="encoder-prompt", daemon=True).start()
    while True:
        session.check()
        try:
            ok, value = response.get(timeout=0.02)
        except queue.Empty:
            continue
        session.check()
        if not ok:
            if isinstance(value, KeyboardInterrupt):
                raise value
            raise VerificationError("operator input unavailable/cancelled") from value
        return value


def confirm(session, prompt, expected, input_fn=input):
    if operator_input(session, prompt, input_fn).strip() != expected:
        raise VerificationError("operator did not confirm " + expected)


def evaluate_result(frame):
    """Do not upgrade missing/unknown reference or inconsistent device data."""
    result = dict(frame)
    expected_reference = ("manual_output_turns" if frame["mode"] == "manual"
                          else "output_index")
    result["host_status"] = "NOT_MEASURED"
    if (frame["reference"] != expected_reference
            or frame["status"] == "NOT_MEASURED"
            or any(frame[k] is None for k in ("cpr", "error_pct", "ratio_inferred"))
            or frame["ratio_status"] != "INFERRED_ASSUMING_11"):
        result["host_reason"] = "missing or unknown output-revolution reference"
        return result
    cpr = abs(frame["delta"]) / frame["turns"]
    error = (cpr - EXPECTED_CPR) / EXPECTED_CPR * 100.0
    sign = (frame["delta"] > 0) - (frame["delta"] < 0)
    consistent = (cpr > 0
                  and math.isclose(frame["cpr"], cpr, rel_tol=1e-5, abs_tol=0.01)
                  and math.isclose(frame["error_pct"], error, abs_tol=0.02)
                  and math.isclose(frame["ratio_inferred"], cpr / ENCODER_PULSES,
                                   rel_tol=1e-5, abs_tol=0.01)
                  and frame["direction"] == sign
                  and ((frame["mode"] == "manual" and frame["command_direction"] == 0)
                       or (frame["mode"] == "indexed"
                           and frame["command_direction"] == sign)))
    result["host_cpr"] = cpr
    result["host_error_pct"] = error
    result["host_ratio_inferred_assuming_11"] = cpr / ENCODER_PULSES
    result["host_status"] = ("PASS" if consistent and abs(error) <= TOLERANCE_PCT
                             and frame["status"] == "PASS" else "FAIL")
    result["host_reason"] = ("measurement within tolerance" if result["host_status"] == "PASS"
                             else "device failure, inconsistent values, or CPR/direction error")
    return result


def _spread(values):
    if len(values) < 2 or min(values) <= 0:
        return None
    return (max(values) - min(values)) / (sum(values) / len(values)) * 100.0


def summarize(results):
    """Repeatability groups and cross-direction/speed comparisons use <=0.5%."""
    wheels = {}
    for wheel in WHEELS:
        items = [r for r in results if r["wheel"] == wheel]
        if not items:
            continue
        groups = {}
        for item in items:
            key = "%s@%s" % (item.get("requested_direction", item["command_direction"]),
                              item.get("duty_pct", 0))
            groups.setdefault(key, []).append(item)
        repeatability = {}
        for key, group in groups.items():
            values = [r["host_cpr"] for r in group if "host_cpr" in r]
            spread = _spread(values)
            repeatability[key] = {
                "trials": len(group), "spread_pct": spread,
                "status": ("NOT_MEASURED" if spread is None or len(values) != len(group)
                           else "PASS" if spread <= TOLERANCE_PCT else "FAIL"),
            }
        measured = [r for r in items if "host_cpr" in r]
        spread = _spread([r["host_cpr"] for r in measured])
        directions = {r.get("requested_direction", r["command_direction"])
                      for r in measured}
        cross_status = ("NOT_MEASURED" if spread is None
                        or not {-1, 1}.issubset(directions)
                        or len(measured) != len(items)
                        else "PASS" if spread <= TOLERANCE_PCT else "FAIL")
        statuses = [r["host_status"] for r in items]
        # Passive mode takes one measurement per physical direction, not repeated
        # same-direction trials. Do not claim its within-direction repeatability.
        if any(r["mode"] == "indexed" for r in items):
            statuses += [g["status"] for g in repeatability.values()]
        statuses += [cross_status]
        wheels[wheel] = {
            "repeatability": repeatability,
            "cross_direction_speed_spread_pct": spread,
            "cross_direction_speed_status": cross_status,
            "status": ("FAIL" if "FAIL" in statuses else
                       "NOT_MEASURED" if "NOT_MEASURED" in statuses else "PASS"),
        }
    return wheels


def shared_calibration(results, requested_wheels):
    measured = [r for r in results if "host_cpr" in r]
    observed = {r["wheel"] for r in measured}
    spread = _spread([r["host_cpr"] for r in measured])
    valid = (len(observed) >= 2 and observed == set(requested_wheels)
             and len(measured) == len(results) and spread is not None)
    return {"cross_wheel_spread_pct": spread if valid else None,
            "status": ("NOT_MEASURED" if not valid else
                       "PASS" if spread <= TOLERANCE_PCT
                       and all(r["host_status"] == "PASS" for r in measured) else "FAIL"),
            "note": "Shared CPR calibration supported only for measured wheels; "
            "no independent gearbox-ratio claim."}


def write_reports(prefix, report, statuses):
    """Called only after serial shutdown: filesystem stalls cannot delay HB."""
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    report_path = Path(str(prefix) + ".json")
    status_path = Path(str(prefix) + "_status.csv")
    result_path = Path(str(prefix) + "_results.csv")
    report["artifacts"] = {"json": str(report_path), "status_csv": str(status_path),
                           "results_csv": str(result_path)}
    # Exclusive creation avoids silently overwriting a previous bench record.
    with status_path.open("x", newline="", encoding="utf-8") as stream:
        fields = ["host_monotonic", "state", "wheel", "FL", "FR", "RL", "RR",
                  "duty", "fault", "index_edges", "FL_edges", "FR_edges",
                  "RL_edges", "RR_edges"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for status in statuses:
            writer.writerow({
                **{k: status[k] for k in
                   ("host_monotonic", "state", "wheel", "duty", "fault", "index_edges")},
                **dict(zip(WHEELS, status["counts"])),
                **dict(zip((w + "_edges" for w in WHEELS), status.get("edges", []))),
            })
    fields = sorted({k for r in report["results"] for k in r})
    with result_path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields or ["host_status"])
        writer.writeheader()
        writer.writerows(report["results"])
    with report_path.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    return report_path


def _wait_seconds(session, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        session.check()
        time.sleep(min(0.02, max(0.0, end - time.monotonic())))
    session.check()


def wait_stable(session, states=("idle", "complete"), seconds=1.2, timeout=15.0):
    """Require fresh, unchanged reported counts AND a full host-side dwell."""
    started = time.monotonic()
    stable_since = None
    baseline = None
    first_sample = None
    while time.monotonic() - started < timeout:
        session.check()
        captures = session.snapshot()
        now = time.monotonic()
        if captures:
            latest = captures[-1]
            signature = (tuple(latest["counts"]), tuple(latest.get("edges", [])),
                         latest["state"])
            if (latest["state"] not in states
                    or now - latest["host_monotonic"] > 0.6):
                stable_since = None
                baseline = None
            elif signature != baseline:
                baseline = signature
                stable_since = now
                first_sample = latest["host_monotonic"]
            elif (stable_since is not None and now - stable_since >= seconds
                  and latest["host_monotonic"] - first_sample >= seconds):
                return latest
        time.sleep(0.02)
    raise VerificationError("counts/state did not settle before endpoint timeout")


def _accept_result(session, report, wheel, direction, turns, mode, duty=0,
                   trial=1, timeout=180.0):
    frame = session.wait_for("result", timeout=timeout)
    if (frame["wheel"] != wheel or frame["mode"] != mode
            or frame["turns"] != turns
            or frame["command_direction"] != (direction if mode == "indexed" else 0)):
        raise VerificationError("result does not match the single requested trial")
    result = evaluate_result(frame)
    result.update(requested_direction=direction, duty_pct=duty, trial=trial)
    result["physical_direction_verified"] = False
    if (mode == "manual" and result["host_status"] != "NOT_MEASURED"
            and frame["direction"] != direction):
        result["host_status"] = "FAIL"
        result["host_reason"] = "manual encoder polarity does not match operator-requested direction"
    report["results"].append(result)
    if "active_trial" in report:
        report["active_trial"]["measurement_received"] = True
    print("%s direction %+d: %s, CPR %s (physical direction requires operator confirmation)" %
          (wheel, direction, result["host_status"], result.get("host_cpr", "not measured")))
    if result["host_status"] != "PASS":
        raise VerificationError("trial " + result["host_status"] + ": " + result["host_reason"])


def passive(session, args, report, input_fn):
    confirm(session,
            "PASSIVE: disconnect motor power, RUN off, raise/secure chassis. "
            "Do not force a gearbox. Type PASSIVE SAFE: ",
            "PASSIVE SAFE", input_fn)
    operator_input(session, "Leave every shaft still for idle-noise observation. Enter: ",
                   input_fn)
    initial = max(0, len(session.snapshot()) - 1)
    print("Observing idle encoder noise for %g seconds." % args.idle_seconds)
    _wait_seconds(session, args.idle_seconds)
    captures = session.snapshot()[initial:]
    if len(captures) < 2:
        raise VerificationError("insufficient status samples for idle observation")
    counts = list(zip(*(s["counts"] for s in captures)))
    spans = [max(c) - min(c) for c in counts]
    raw_spans = None
    if all("edges" in s for s in captures):
        raw = list(zip(*(s["edges"] for s in captures)))
        raw_spans = [max(c) - min(c) for c in raw]
    noisy = any(spans) or (raw_spans is not None and any(raw_spans))
    report["idle_noise"] = {"seconds": args.idle_seconds, "count_spans": spans,
                            "raw_edge_spans": raw_spans,
                            "status": "FAIL" if noisy else "PASS"}
    if noisy:
        raise VerificationError("counts changed during stationary idle observation")
    for wheel in args.wheels:
        for direction, label in ((1, "forward"), (-1, "backward")):
            operator_input(
                session, "%s: identify ONLY this channel; mark the OUTPUT shaft. "
                "Prepare %d full %s output turns. All shafts STOPPED/settled; Enter "
                "to snapshot start (direction is your physical observation): " %
                (wheel, args.turns, label), input_fn)
            wait_stable(session)
            initial_capture = max(0, len(session.snapshot()) - 1)
            report["active_trial"] = {"wheel": wheel, "mode": "manual",
                                      "direction": direction, "turns": args.turns}
            session.command("MANUAL %s %d" % (wheel, args.turns))
            operator_input(
                session, "Manually turn ONLY %s exactly %d full %s output turns. "
                "STOP and let all shafts settle before Enter to snapshot end: " %
                (wheel, args.turns, label), input_fn)
            wait_stable(session, states=("manual",))
            session.command("END")
            _accept_result(session, report, wheel, direction, args.turns, "manual",
                           timeout=args.trial_timeout)
            wait_stable(session)
            trial_captures = session.snapshot()[initial_capture:]
            trial_counts = list(zip(*(s["counts"] for s in trial_captures)))
            trial_edges = (list(zip(*(s["edges"] for s in trial_captures)))
                           if all("edges" in s for s in trial_captures) else None)
            changed = [WHEELS[i] for i in range(4)
                       if i != WHEELS.index(wheel)
                       and (max(trial_counts[i]) != min(trial_counts[i])
                            or (trial_edges is not None and
                                max(trial_edges[i]) != min(trial_edges[i])))]
            report["results"][-1]["other_channels_changed"] = changed
            if changed:
                report["results"][-1]["host_status"] = "FAIL"
                raise VerificationError("channel identity failed: other encoder channels changed")
            confirm(session, "Confirm observed OUTPUT rotation was %s for %s "
                    "(host cannot determine physical direction). Type DIRECTION VERIFIED: " %
                    (label, wheel), "DIRECTION VERIFIED", input_fn)
            report["results"][-1]["physical_direction_verified"] = True
            report.pop("active_trial")


def indexed(session, args, report, input_fn):
    if not session.hello["powered"] or not session.hello["index"]:
        raise VerificationError("indexed mode requires powered-enabled firmware AND external output index")
    print("WARNING: POWERED BENCH MOTION. Secure/raise chassis, fit external OUTPUT "
          "index on GPIO35, use a current-limited supply and accessible independent "
          "physical motor-power stop. GPIO0 is hold-to-run, not an emergency stop. "
          "Release GPIO0 between EVERY trial; software cannot guarantee a stop.")
    confirm(session, "Only if the bench is safe, type CONFIRM BENCH: ",
            "CONFIRM BENCH", input_fn)
    wait_stable(session)
    session.command("CONFIRM BENCH")
    for wheel in args.wheels:
        confirm(session, "%s: physically reattach and verify external OUTPUT reference "
                "on THIS wheel; keep other wheels clear. Type REFERENCE %s: " %
                (wheel, wheel), "REFERENCE " + wheel, input_fn)
        confirm(session, "%s: verify command +1 rolls this corner forward and -1 "
                "backward; stop/reconfigure if not known. Type DIRECTION VERIFIED: " %
                wheel, "DIRECTION VERIFIED", input_fn)
        for duty in args.duties:
            for direction in (1, -1):
                for trial in range(1, args.trials + 1):
                    confirm(session, "%s direction %+d duty %d%% trial %d: RELEASE GPIO0 "
                            "now. Authorize this trial only; after command, freshly "
                            "press and HOLD GPIO0 per firmware, release to abort. "
                            "Type RUN %s: " % (wheel, direction, duty, trial, wheel),
                            "RUN " + wheel, input_fn)
                    wait_stable(session)
                    report["active_trial"] = {
                        "wheel": wheel, "mode": "indexed", "direction": direction,
                        "turns": args.turns, "duty_pct": duty, "trial": trial}
                    session.command("RUN %s %d %d %d" %
                                    (wheel, direction, duty, args.turns))
                    _accept_result(session, report, wheel, direction, args.turns,
                                   "indexed", duty, trial, args.trial_timeout)
                    confirm(session, "Release GPIO0. Confirm actual physical direction "
                            "matched the requested direction; otherwise stop. "
                            "Type DIRECTION VERIFIED: ", "DIRECTION VERIFIED", input_fn)
                    report["results"][-1]["physical_direction_verified"] = True
                    report.pop("active_trial")


def bounded_int(low, high):
    def parse(text):
        try:
            value = int(text)
        except ValueError as exc:
            raise argparse.ArgumentTypeError("expected integer") from exc
        if not low <= value <= high:
            raise argparse.ArgumentTypeError("must be %d..%d" % (low, high))
        return value
    return parse


def positive_seconds(text):
    try:
        value = float(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected finite positive seconds") from exc
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("expected finite positive seconds")
    return value


def duty_list(text):
    try:
        values = [bounded_int(1, 25)(part) for part in text.split(",")]
    except argparse.ArgumentTypeError:
        raise argparse.ArgumentTypeError("duties must be comma-separated integers 1..25")
    if len(set(values)) != len(values):
        raise argparse.ArgumentTypeError("duplicate duties are not allowed")
    return values


def argument_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--mode", choices=("passive", "indexed"), default="passive")
    parser.add_argument("--wheel", choices=(*WHEELS, "all"), default="all")
    parser.add_argument("--turns", type=bounded_int(1, 50), default=10)
    parser.add_argument("--trials", type=bounded_int(1, 20), default=3)
    parser.add_argument("--duties", type=duty_list, default=[20], metavar="20[,25]")
    parser.add_argument("--idle-seconds", type=positive_seconds, default=30.0)
    parser.add_argument("--trial-timeout", type=positive_seconds, default=180.0)
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--output-prefix", type=Path)
    output.add_argument("--output-dir", type=Path, default=Path("encoder-results"))
    return parser


def main(argv=None, serial_factory=None, input_fn=input):
    args = argument_parser().parse_args(argv)
    args.wheels = WHEELS if args.wheel == "all" else (args.wheel,)
    timestamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    prefix = args.output_prefix or args.output_dir / ("encoder_" + timestamp)
    report = {"started_utc": timestamp, "mode": args.mode, "results": [],
              "status": "NOT_MEASURED", "execution_status": "INCOMPLETE",
              "failures": [], "unmeasured_trials": [],
              "ratio_note": "Inferred ONLY assuming 11 A cycles per motor revolution; "
              "not an independent gearbox-ratio measurement.",
              "configuration": {"wheels": list(args.wheels), "turns": args.turns,
                                "trials": args.trials, "duties": args.duties},
              "tolerance_pct": TOLERANCE_PCT}
    session = None
    statuses = []
    try:
        # Reserve no files while HB is active; reject existing paths up front.
        if any(Path(str(prefix) + suffix).exists()
               for suffix in (".json", "_status.csv", "_results.csv")):
            raise VerificationError("output artifacts already exist; choose a fresh prefix")
        if args.mode == "indexed" and input_fn is input and not sys.stdin.isatty():
            raise VerificationError("indexed mode requires an interactive terminal for physical authorization")
        session = SerialSession(args.port, serial_factory=serial_factory)
        report["hello"] = session.start()
        if args.mode == "passive":
            passive(session, args, report, input_fn)
        else:
            indexed(session, args, report, input_fn)
        report["execution_status"] = "COMPLETE"
    except (Exception, KeyboardInterrupt) as exc:
        report["failures"].append("interrupted" if isinstance(exc, KeyboardInterrupt)
                                  else str(exc))
        report["execution_status"] = "ABORTED"
        if "active_trial" in report:
            active = report.pop("active_trial")
            if not active.get("measurement_received"):
                report["unmeasured_trials"].append({
                    **active, "status": "NOT_MEASURED",
                    "reason": report["failures"][-1]})
    finally:
        if session is not None:
            session.close()
            statuses = session.snapshot()
            report["boot_messages"] = session.boot_lines
            if session.error is not None and str(session.error) not in report["failures"]:
                report["failures"].append(str(session.error))
    report["wheels"] = summarize(report["results"])
    report["shared_calibration"] = shared_calibration(report["results"], args.wheels)
    wheel_statuses = [w["status"] for w in report["wheels"].values()]
    if (report["failures"] or "FAIL" in wheel_statuses
            or report["shared_calibration"]["status"] == "FAIL"):
        report["status"] = "FAIL"
    elif len(wheel_statuses) == len(args.wheels) and all(s == "PASS" for s in wheel_statuses):
        report["status"] = "PASS"
    try:
        report_path = write_reports(prefix, report, statuses)
        print("%s: %s" % (report["status"], report_path))
    except (OSError, ValueError) as exc:
        print("Report write failed: %s" % exc, file=sys.stderr)
        return 1
    for failure in report["failures"]:
        print("Verification stopped: " + failure, file=sys.stderr)
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
