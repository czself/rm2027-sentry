#!/usr/bin/env python3
"""Read 54-channel JustFloat telemetry and exercise existing bench commands.

No gains are written. YG is a delta from the yaw AT COMMAND EXECUTION, whereas
PG is an absolute pitch. Each test's requested pitch delta is added to the
measured pitch baseline, then clamped to [-13, 16.5] degrees for PG.
The operator must supply a stationary visual target, ready RC (SA up, SB middle
for 1d/2d, SB up or middle for spin) and a clear, supported test arrangement.
The 54-channel stream has NO axis ID or TRACKING bit. AXIS switches discard at
least three frames and require three matching PID fingerprints (ch31..36).
Defaults match the current sentinel configuration; --yaw-gains/--pitch-gains
only change the expected fingerprints, never the controller gains.
After synchronization, isolated malformed frames are counted and skipped;
an oversized fragment can recover its last 216 bytes when plausible. Five
consecutive bad frames or the telemetry watchdog abort the test. Result and
final summary events include the cumulative dropped_frames count.

Times use the board's ch0 timestamp, with monotonic-clock deadlines/watchdogs;
they are not fabricated by timestamping each frame in a serial read batch.
Release time is estimated from the latest board timestamp plus host elapsed
time; command transport/control latency is therefore included in react_s.
The return target is the stable pre-excitation reference, NOT the changing
reference during release. Metrics (degrees, seconds, degrees/second):
  react_s: first movement >=0.2 deg toward that return target after release.
  move_s: react to first entry into +/-0.8 deg of the return target.
  set_s: release to entry into +/-0.8 deg that persists through the end, with
         at least 0.2 s remaining; null when not observed or not displaced.
  ov_deg: peak distance beyond the return target in the return direction.
  gmax_deg_s: peak absolute gyro over the release observation window.
  gstd_deg_s: gyro population standard deviation in the final 0.3 s.
Final errors are angle minus the baseline reference (not a stepped bench ref).
"relocked_inferred" requires reference AND angle to return to that baseline;
"held_inferred" requires a stable reference/pose near the displaced release
position. These describe observations; neither proves TRACKING or target loss.
If neither is established, outcome is unknown/unsettled and times stay null.

2d repeats all corners for Y, then for P: these are separate trials, NOT
simultaneous samples. The unsampled axis cannot be checked during a trial.
Spin records Y for 2.5 s then P for 2.5 s (switch warmup excluded), without
PG/YG excitation. Per-frame gyro protection also applies ONLY to the sampled
axis. RC, stop and safety are checked on every decoded frame, including warmup.
All four sticks must be centered for 1d/2d; only right/gimbal sticks for spin.
On every exit, finally attempts ONE write of PGR\\nYGR\\n, reports cleanup
failures and returns failure. Optional --restore-axis-p runs before close.

Examples (these open a real port only when explicitly executed):
  python3 verify_gimbal_acceptance.py --1d --hold 1.0 --window 1.2
  python3 verify_gimbal_acceptance.py --2d --port /dev/ttyACM0
  python3 verify_gimbal_acceptance.py --spin
Import FrameDecoder, Link, response_metrics or run_suite for fake-serial tests.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import statistics
import struct
import sys
import time

TAIL = b"\x00\x00\x80\x7f"
CHANNELS = 54
PAYLOAD_BYTES = CHANNELS * 4
FRAME_BYTES = PAYLOAD_BYTES + len(TAIL)
MAX_SYNC_BYTES = FRAME_BYTES * 32
MAX_CONSECUTIVE_BAD = 5
PITCH_MIN, PITCH_MAX = -13.0, 16.5
RESTORE_TOLERANCE_DEG = 1.2
DEFAULT_YAW_GAINS = (32.0, 0.0, 0.95, 200.0, 15.0, 0.0)
DEFAULT_PITCH_GAINS = (60.0, 0.0, 0.60, 55.0, 75.0, 0.0)
YAW_STEPS = (10, 15, 19, -10, -15, -19)
PITCH_STEPS = (-10, -14, 8, 10)
CORNERS = ((-12, -12), (-12, 9), (12, -12), (12, 9), (20, -14), (-20, 10))


class SafetyAbort(RuntimeError):
    """Invalid state, stream or experiment: release references and stop."""


def plausible(v):
    """Structural validation only; do not bound multi-turn yaw to +/-2000."""
    if len(v) != CHANNELS or not all(math.isfinite(x) for x in v):
        return False
    if v[0] < 0 or v[1] not in (0, 1, 2):
        return False
    for i in (39, 40, 41, 42, 46, 47):
        if v[i] not in (0, 1):
            return False
    return (float(v[43]).is_integer() and 0 <= v[43] <= 15
            and v[44] in (0, 1, 2, 3) and v[45] in (0, 1, 2, 3)
            and v[48] in (0, 1, 2, 3) and float(v[49]).is_integer()
            and float(v[21]).is_integer() and 0 <= v[21] <= 8191
            and all(abs(v[i]) <= 1.01 for i in (50, 51, 52, 53)))


class FrameDecoder:
    """Recover 54-channel frames across isolated USB-CDC byte loss.

    Ignore fragments until the first complete, plausible frame establishes
    synchronization. Startup scanning is bounded by MAX_SYNC_BYTES and Link's
    telemetry watchdog. Once synced, short/invalid frames are dropped; oversized
    fragments may recover a plausible 216-byte suffix. Only five consecutive
    bad frames populate errors, which Link treats as fatal. Recovered suffixes
    count as one drop and reset the consecutive-bad counter.
    """

    def __init__(self):
        self.buffer = bytearray()
        self.started = False
        self.sync_bytes = 0
        self.dropped_frames = 0
        self.consecutive_bad = 0
        self.truncated_prefix = False
        self.errors = []

    def _drop_frame(self, reason):
        self.dropped_frames += 1
        self.consecutive_bad += 1
        if self.consecutive_bad >= MAX_CONSECUTIVE_BAD:
            self.errors.append(f"{self.consecutive_bad} consecutive bad frames: {reason}")

    def feed(self, chunk):
        if self.errors:
            return []
        if not self.started:
            self.sync_bytes += len(chunk)
        self.buffer.extend(chunk)
        out = []
        while True:
            pos = self.buffer.find(TAIL)
            if pos < 0:
                if self.started and len(self.buffer) > FRAME_BYTES * 8:
                    # Bound memory while retaining enough bytes for a complete
                    # suffix plus a split tail. No delimiter means no complete
                    # candidate yet; Link's valid-frame watchdog stays active.
                    self.truncated_prefix = True
                    del self.buffer[:-(PAYLOAD_BYTES + len(TAIL) - 1)]
                break
            raw = bytes(self.buffer[:pos])
            del self.buffer[:pos + 4]
            oversized = self.truncated_prefix or len(raw) > PAYLOAD_BYTES
            self.truncated_prefix = False
            if not self.started and len(raw) != PAYLOAD_BYTES:
                continue
            if len(raw) < PAYLOAD_BYTES:
                self._drop_frame(f"wrong payload size: {len(raw)}, expected 216")
                if self.errors:
                    break
                continue
            values = struct.unpack("<54f", raw[-PAYLOAD_BYTES:])
            if not plausible(values):
                if self.started:
                    self._drop_frame("nonfinite or invalid 54-channel frame")
                    if self.errors:
                        break
                continue
            if self.started and oversized:
                self.dropped_frames += 1
            self.started = True
            self.consecutive_bad = 0
            out.append(values)
        if not self.started and self.sync_bytes > MAX_SYNC_BYTES:
            self.errors.append("no valid 54-channel frame within startup byte limit")
            del self.buffer[:-3]
        return out


@dataclass(frozen=True)
class Sample:
    t: float  # board uptime, seconds
    received: float  # host monotonic time of this read
    v: tuple

    def __getitem__(self, channel):
        return self.v[channel]


def mean(samples, channel):
    return statistics.fmean(s[channel] for s in samples) if samples else None


def stdev(samples, channel):
    return statistics.pstdev(s[channel] for s in samples) if samples else None


def tail(samples, seconds=0.3):
    return [s for s in samples if s.t >= samples[-1].t - seconds] if samples else []


def span(samples, channel):
    values = [s[channel] for s in samples]
    return max(values) - min(values) if values else None


def gains_match(sample, expected):
    return all(math.isclose(sample[31 + i], x, rel_tol=0.0001, abs_tol=0.001)
               for i, x in enumerate(expected))


def check_safety(s, spin=False, stick_limit=0.04):
    if s[47] != 0 or abs(s[6]) >= 500:
        raise SafetyAbort(f"estop={s[47]:g} or sampled gyro={s[6]:g} exceeds limit")
    if (s[39] != 1 or s[40] != 1 or s[41] != 0 or s[42] != 0
            or s[46] != 1 or s[48] != 2 or s[49] != 0
            or (int(s[43]) & 15) != 15 or s[44] != 1):
        raise SafetyAbort("RC invalid/offline, SA not up, enable absent, or safety not ACTIVE/clear")
    if s[45] not in ((1, 2) if spin else (2,)):
        raise SafetyAbort("SB must be middle for 1d/2d, up or middle for spin")
    sticks = (52, 53) if spin else (50, 51, 52, 53)
    if any(abs(s[i]) > stick_limit for i in sticks) or abs(s[2]) > 0.5:
        raise SafetyAbort("operator gimbal/chassis stick is not centered")
    if s[1] != 0:
        raise SafetyAbort("sampled gimbal axis is not in ANGLE mode (0)")


class Link:
    """Serial-like object injection keeps decoding and suites testable offline."""

    def __init__(self, serial_port, *, spin=False, timeout=0.35,
                 clock=time.monotonic, stick_limit=0.04):
        self.ser = serial_port
        self.spin = spin
        self.timeout = timeout
        self.clock = clock
        self.stick_limit = stick_limit
        self.decoder = FrameDecoder()
        self.pending = deque()
        self.last = None
        self.last_arrival = clock()
        self.expected_gains = None

    def next(self, deadline=None):
        while True:
            if self.pending:
                sample = self.pending.popleft()
                check_safety(sample, self.spin, self.stick_limit)
                if self.expected_gains is not None and not gains_match(sample, self.expected_gains):
                    raise SafetyAbort("axis PID fingerprint changed during recording")
                self.last = sample
                return sample
            now = self.clock()
            if now - self.last_arrival > self.timeout:
                raise SafetyAbort("telemetry timeout")
            if deadline is not None and now > deadline:
                raise SafetyAbort("telemetry capture exceeded monotonic deadline")
            chunk = self.ser.read(max(1, min(4096, getattr(self.ser, "in_waiting", 0) or FRAME_BYTES)))
            now = self.clock()
            values = self.decoder.feed(chunk)
            if self.decoder.errors:
                raise SafetyAbort("telemetry format lost: " + self.decoder.errors[0])
            previous = self.pending[-1] if self.pending else self.last
            for v in values:
                s = Sample(v[0] / 1000.0, now, v)
                check_safety(s, self.spin, self.stick_limit)
                if previous is not None:
                    gap = s.t - previous.t
                    if gap < 0 or gap > self.timeout:
                        raise SafetyAbort("board timestamp reset or telemetry gap")
                    if gap == 0:
                        continue
                self.pending.append(s)
                previous = s
            if values:
                self.last_arrival = now

    def mark(self):
        return (self.last.t + max(0.0, self.clock() - self.last.received)
                if self.last else 0.0)

    def write(self, payload):
        """A multi-line payload is ONE write; never retry a relative YG."""
        now = self.clock()
        if self.last is None or now - self.last.received > self.timeout:
            raise SafetyAbort("no fresh telemetry before command")
        check_safety(self.last, self.spin, self.stick_limit)
        n = self.ser.write(payload)
        if n != len(payload):
            raise SafetyAbort("short serial write; command will not be retried")
        return self.mark()

    def capture(self, seconds, start=None):
        if self.last is None:
            self.next(self.clock() + self.timeout)
        begin = self.mark() if start is None else start
        end = begin + seconds
        deadline = self.clock() + seconds + max(0.5, self.timeout * 2)
        samples = []
        while True:
            s = self.next(deadline)
            if s.t >= begin:
                samples.append(s)
            if s.t >= end:
                break
        if len(samples) < 5:
            raise SafetyAbort("too few telemetry frames")
        return samples

    def select_axis(self, axis, expected):
        self.expected_gains = None
        self.write(f"AXIS {axis}\n".encode("ascii"))
        deadline = self.clock() + 1.2
        # Includes frames already queued before the write: discard all of those,
        # followed by at least three freshly read frames.
        discard = len(self.pending) + 3
        matches = 0
        count = 0
        while matches < 3:
            s = self.next(deadline)
            count += 1
            if count <= discard:
                continue
            matches = matches + 1 if gains_match(s, expected) else 0
        self.expected_gains = expected


def stable_baseline(samples, error_limit=0.7):
    end = tail(samples)
    if (end[-1].t - end[0].t < 0.2 or span(end, 3) > 0.4
            or span(end, 4) > 0.5 or abs(mean(end, 5)) > error_limit):
        raise SafetyAbort("baseline reference/pose is not stable; inspect target and gimbal")
    return mean(end, 3)


def settled(samples, target, band=0.8):
    """Earliest final uninterrupted in-band run lasting >=0.2 board seconds."""
    start = None
    for s in samples:
        if abs(s[4] - target) <= band:
            start = s.t if start is None else start
        else:
            start = None
    return start if start is not None and samples[-1].t - start >= 0.2 else None


def response_metrics(samples, baseline, release_angle, release_ref, release_t,
                     displaced_ready=True):
    samples = [s for s in samples if s.t >= release_t]
    if not samples:
        raise SafetyAbort("empty release window")
    end = tail(samples)
    final_error = mean(end, 4) - baseline
    distance = abs(baseline - release_angle)
    direction = 1.0 if baseline > release_angle else -1.0
    returned_ref = abs(mean(end, 3) - baseline) <= 0.8 and span(end, 3) <= 0.4
    relocked = (displaced_ready and distance >= 1.5 and returned_ref
                and settled(samples, baseline) is not None)
    held = (displaced_ready and distance >= 1.5 and span(end, 3) <= 0.4
            and abs(mean(end, 3) - release_ref) <= 0.5
            and abs(mean(end, 4) - release_angle) <= 0.7
            and span(end, 4) <= 0.5)
    reacted = next((s.t for s in samples
                    if direction * (s[4] - release_angle) >= 0.2), None)
    entered = (next((s.t for s in samples if reacted is not None and s.t >= reacted
                     and abs(s[4] - baseline) <= 0.8), None)
               if displaced_ready and distance >= 0.5 else None)
    set_at = settled(samples, baseline) if relocked else None
    return {
        "outcome": ("relocked_inferred" if relocked else "held_inferred" if held
                    else "unknown/unsettled"),
        "displaced_ready": displaced_ready,
        "react_s": max(0.0, reacted - release_t) if relocked and reacted is not None else None,
        "move_s": max(0.0, entered - reacted) if relocked and entered is not None else None,
        "set_s": max(0.0, set_at - release_t) if set_at is not None else None,
        "ov_deg": max(0.0, max(direction * (s[4] - baseline) for s in samples)),
        "gmax_deg_s": max(abs(s[6]) for s in samples),
        "gstd_deg_s": stdev(end, 6), "final_error_deg": final_error,
        "final_control_error_deg": mean(end, 3) - mean(end, 4),
        "final_reference_deg": mean(end, 3), "reference_span_deg": span(end, 3),
        "release_angle_deg": release_angle, "release_reference_deg": release_ref,
        "baseline_reference_deg": baseline,
        "observed_s": samples[-1].t - release_t, "frames": len(samples),
    }


def emit(event, **values):
    print(json.dumps({"event": event, **values}, ensure_ascii=False, allow_nan=False), flush=True)


def select_and_baseline(link, axis, args, error_limit=0.7):
    gains = args.yaw_gains if axis == "Y" else args.pitch_gains
    link.select_axis(axis, gains)
    return stable_baseline(link.capture(0.5), error_limit=error_limit)


def restore_baselines(link, baselines, selected, args):
    """Return from an out-of-view hold before the next relative YG trial.

    Sample each involved axis before ONE correction. Never resend YG using an
    old delta. This recovery is explicitly separate from measured excitation.
    """
    current = {}
    for axis in baselines:
        select_and_baseline(link, axis, args, error_limit=RESTORE_TOLERANCE_DEG)
        current[axis] = link.last[4]
    needs_restore = any(abs(current[a] - baselines[a]) > 0.6 for a in baselines)
    if needs_restore:
        commands = []
        if "P" in baselines:
            commands.append(f"PG {baselines['P']:.6f}\n")
        if "Y" in baselines:
            # Read Y last so the relative correction uses a fresh current yaw.
            select_and_baseline(link, "Y", args, error_limit=RESTORE_TOLERANCE_DEG)
            commands.append(f"YG {baselines['Y'] - link.last[4]:.6f}\n")
        emit("restore_baseline", command="".join(commands).strip())
        mark = link.write("".join(commands).encode("ascii"))
        link.capture(args.hold, mark)
        for axis in baselines:
            select_and_baseline(link, axis, args, error_limit=RESTORE_TOLERANCE_DEG)
            if abs(link.last[4] - baselines[axis]) > RESTORE_TOLERANCE_DEG:
                raise SafetyAbort(f"{axis} recovery not reached; relative command will not be repeated")
        link.write(b"PGR\nYGR\n")
    baseline = select_and_baseline(link, selected, args, error_limit=RESTORE_TOLERANCE_DEG)
    if abs(baseline - baselines[selected]) > RESTORE_TOLERANCE_DEG:
        raise SafetyAbort("baseline changed between trials; restore visual target before continuing")
    return baseline


def trial(link, axis, yaw, pitch_delta, baseline, args, label, *, baseline_p):
    requested_pitch = None if pitch_delta is None else baseline_p + pitch_delta
    effective = (None if requested_pitch is None
                 else max(PITCH_MIN, min(PITCH_MAX, requested_pitch)))
    commands = []
    if pitch_delta is not None:
        commands.append(f"PG {effective:g}\n")
    if yaw is not None:
        commands.append(f"YG {yaw:g}\n")
    expected = effective if axis == "P" else link.last[4] + yaw
    emit("displace", label=label, sampled_axis=axis, baseline_pitch=baseline_p,
         requested_delta=pitch_delta, requested_pitch=requested_pitch,
         effective_pitch=effective, yaw_delta=yaw, command="".join(commands).strip(),
         other_axis_observed=False if args.mode == "2d" else None)
    mark = link.write("".join(commands).encode("ascii"))
    displaced = link.capture(args.hold, mark)
    end = tail(displaced)
    ready = (abs(mean(end, 3) - expected) <= 0.6
             and abs(mean(end, 4) - expected) <= 0.7 and span(end, 4) <= 0.5)
    release_angle, release_ref = mean(end, 4), mean(end, 3)
    # Both clear operations share one DMA write. No PG OFF command exists.
    release_t = link.write(b"PGR\nYGR\n")
    samples = link.capture(args.window, release_t)
    result = response_metrics(samples, baseline, release_angle, release_ref, release_t, ready)
    emit("result", label=label, axis=axis, baseline_pitch=baseline_p,
         requested_delta=pitch_delta, requested_pitch=requested_pitch, effective_pitch=effective,
         yaw_delta=yaw, dropped_frames=link.decoder.dropped_frames, **result)
    return result


def spin_summary(samples, axis):
    offsets = [s[23] for s in samples]
    unwrapped = [offsets[0]]
    for before, after in zip(offsets, offsets[1:]):
        unwrapped.append(unwrapped[-1] + (after - before + 180) % 360 - 180)
    def stats(channel):
        vals = [s[channel] for s in samples]
        return {"mean": statistics.fmean(vals), "std": statistics.pstdev(vals),
                "min": min(vals), "max": max(vals), "absmax": max(abs(v) for v in vals)}
    return {"axis": axis, "duration_s": samples[-1].t - samples[0].t,
            "wz_rad_s": stats(24), "base_rate_est_rad_s": stats(25),
            "yaw_offset_raw_span_deg": max(offsets) - min(offsets),
            "yaw_offset_unwrap_span_deg": max(unwrapped) - min(unwrapped),
            "error_deg": stats(5), "current_feedback": stats(20),
            "current_command": stats(18), "gyro_deg_s": stats(6), "frames": len(samples)}


def run_suite(link, args):
    link.capture(0.4)
    if args.mode == "spin":
        emit("sampling", mode="spin", simultaneous=False,
             note="Y 2.5s then P 2.5s; AXIS warmup excluded; no PG/YG excitation")
        for axis, gains in (("Y", args.yaw_gains), ("P", args.pitch_gains)):
            link.select_axis(axis, gains)
            samples = link.capture(2.5)
            emit("spin_result", dropped_frames=link.decoder.dropped_frames,
                 **spin_summary(samples, axis))
        return
    # Clear any previous bench holds before establishing the common baseline.
    link.write(b"PGR\nYGR\n")
    link.capture(0.5)
    baselines = {axis: select_and_baseline(link, axis, args) for axis in ("Y", "P")}
    emit("baseline", **baselines, note="stable reference only; TRACKING unavailable")
    if args.mode == "2d":
        emit("sampling", mode="2d", simultaneous=False,
             note="same six corners repeated in Y and P passes; other axis unobserved per trial")
        for axis in ("Y", "P"):
            for yaw, pitch_delta in CORNERS:
                baseline = restore_baselines(link, baselines, axis, args)
                trial(link, axis, yaw, pitch_delta, baseline, args,
                      f"corner dy={yaw:+g},dp={pitch_delta:+g}", baseline_p=baselines["P"])
    else:
        for axis, steps in (("Y", YAW_STEPS), ("P", PITCH_STEPS)):
            for step in steps:
                baseline = restore_baselines(link, baselines, axis, args)
                trial(link, axis, step if axis == "Y" else None,
                      step if axis == "P" else None, baseline, args, f"{axis} {step:+g}",
                      baseline_p=baselines["P"])
    restore_baselines(link, baselines, "P", args)


def six_gains(text):
    try:
        values = tuple(float(x) for x in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("six comma-separated finite PID gains required") from exc
    if len(values) != 6 or not all(math.isfinite(x) for x in values):
        raise argparse.ArgumentTypeError("six comma-separated finite PID gains required")
    return values


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--1d", "--one-d", dest="mode", action="store_const", const="1d")
    modes.add_argument("--2d", "--two-d", dest="mode", action="store_const", const="2d")
    modes.add_argument("--spin", dest="mode", action="store_const", const="spin")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--window", type=float, default=1.2, help="release observation seconds")
    parser.add_argument("--hold", type=float, default=1.0, help="bench displacement/recovery seconds")
    parser.add_argument("--timeout", type=float, default=0.35, help="maximum telemetry gap seconds")
    parser.add_argument("--stick-limit", type=float, default=0.04)
    parser.add_argument("--yaw-gains", type=six_gains, default=DEFAULT_YAW_GAINS,
                        help="expected ch31..36 only, comma-separated; never writes gains")
    parser.add_argument("--pitch-gains", type=six_gains, default=DEFAULT_PITCH_GAINS)
    parser.add_argument("--restore-axis-p", action="store_true")
    args = parser.parse_args(argv)
    if (not all(math.isfinite(x) for x in (args.window, args.hold, args.timeout, args.stick_limit))
            or args.window < 0.4 or args.hold < 0.4 or not 0.08 <= args.timeout <= 1
            or not 0 <= args.stick_limit <= 0.05 or args.baud <= 0):
        parser.error("window/hold >=0.4, timeout in [0.08,1], stick-limit in [0,0.05], baud >0 required")
    if all(math.isclose(a, b, rel_tol=0.0002, abs_tol=0.002)
           for a, b in zip(args.yaw_gains, args.pitch_gains)):
        parser.error("identical axis PID fingerprints cannot identify a 54-channel stream")
    return args


def main(argv=None, serial_factory=None):
    args = parse_args(argv)
    if serial_factory is None:
        try:
            import serial  # Optional for --help and pure-function tests.
        except ImportError:
            print("需要 pyserial 才能连接串口；--help 与纯函数无需安装。", file=sys.stderr)
            return 2
        serial_factory = serial.Serial
    port = None
    link = None
    status = 0
    try:
        port = serial_factory(args.port, args.baud, bytesize=8, parity="N", stopbits=1,
                              timeout=0.02, write_timeout=0.3)
        reset_input_buffer = getattr(port, "reset_input_buffer", None)
        if callable(reset_input_buffer):
            reset_input_buffer()
        link = Link(port, spin=args.mode == "spin", timeout=args.timeout, stick_limit=args.stick_limit)
        emit("start", mode=args.mode, port=args.port, baud=args.baud, format="54 float LE + 0000807f",
             pitch_limits=[PITCH_MIN, PITCH_MAX], simultaneous=False)
        run_suite(link, args)
    except (SafetyAbort, OSError, RuntimeError, ValueError, KeyboardInterrupt) as exc:
        print(f"ABORT: {exc or 'interrupted'}", file=sys.stderr, flush=True)
        status = 1
    finally:
        if port is not None:
            try:
                payload = b"PGR\nYGR\n"
                if port.write(payload) != len(payload):
                    raise OSError("short cleanup write")
                port.flush()
            except Exception as exc:
                print(f"CLEANUP FAILED: PGR/YGR: {exc}", file=sys.stderr, flush=True)
                status = 1
            if args.restore_axis_p:
                try:
                    if port.write(b"AXIS P\n") != len(b"AXIS P\n"):
                        raise OSError("short AXIS P cleanup write")
                    port.flush()
                except Exception as exc:
                    print(f"CLEANUP FAILED: AXIS P: {exc}", file=sys.stderr, flush=True)
                    status = 1
            try:
                port.close()
            except Exception as exc:
                print(f"CLOSE FAILED: {exc}", file=sys.stderr, flush=True)
                status = 1
        emit("summary", status="completed" if status == 0 else "aborted",
             dropped_frames=link.decoder.dropped_frames if link is not None else 0,
             consecutive_bad=link.decoder.consecutive_bad if link is not None else 0)
    return status


if __name__ == "__main__":
    sys.exit(main())
