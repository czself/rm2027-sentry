"""Record and score manual responses from the standalone camera Pitch bench."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from statistics import median
import struct
import time


FIELDS = (
    "time_ms", "armed", "following", "camera_seq", "image_error_deg",
    "goal_deg", "reference_deg", "pitch_deg", "speed_ref_dps", "gyro_dps",
    "can_output", "cv", "pa_kp", "pa_ki", "pa_kd", "ps_kp", "ps_ki", "ps_kd",
)
GAINS = FIELDS[11:]
FRAME = struct.Struct("<18f")
MOTOR_FIELDS = ("motor_current_raw", "motor_temperature_c", "motor_angle_deg")
MOTOR_FRAME = struct.Struct("<21f")
BENCH_FRAME = struct.Struct("<22f")
BENCH_FIELDS = (*FIELDS, *MOTOR_FIELDS, "bench_state")
FRAME_BY_SIZE = {layout.size: layout for layout in (FRAME, MOTOR_FRAME, BENCH_FRAME)}
TAIL = b"\x00\x00\x80\x7f"
MAX_GAP_MS = 80


def valid_frame(values):
    return (all(math.isfinite(value) for value in values)
            and values[0] >= 0 and values[0].is_integer()
            and values[1] in (0, 1) and values[2] in (0, 1)
            and values[3] >= 0 and values[3].is_integer())


class FrameDecoder:
    def __init__(self):
        self.buffer = bytearray()
        self.seen_tail = False
        self.discarded = 0
        self.pending = None
        self.byte_count = 0
        self.payload_sizes = Counter()

    def feed(self, chunk):
        self.byte_count += len(chunk)
        self.buffer.extend(chunk)
        while (end := self.buffer.find(TAIL)) >= 0:
            payload = self.buffer[:end]
            del self.buffer[:end + len(TAIL)]
            if self.seen_tail:
                self.payload_sizes[end + self.discarded] += 1
            layout = FRAME_BY_SIZE.get(end) if self.seen_tail and not self.discarded else None
            self.seen_tail = True
            self.discarded = 0
            values = layout.unpack(payload) if layout is not None else ()
            if not values or not valid_frame(values):
                self.pending = None
                continue
            if (self.pending is None or len(values) != len(self.pending)
                    or values[0] <= self.pending[0]):
                self.pending = values
                continue
            yield self.pending
            self.pending = values
        if len(self.buffer) > BENCH_FRAME.size + len(TAIL) - 1:
            self.pending = None
            trim = len(self.buffer) - (len(TAIL) - 1)
            self.discarded += trim
            del self.buffer[:trim]


def capture(args):
    try:
        import serial
    except ImportError as error:
        raise ValueError("录波需要 Python 的 pyserial 包") from error

    decoder = FrameDecoder()
    count = 0
    with serial.Serial(args.port, 115200, timeout=0.05) as port:
        with args.csv.open("x", encoding="utf-8", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(BENCH_FIELDS)
            deadline = time.monotonic() + args.seconds
            try:
                while time.monotonic() < deadline:
                    for frame in decoder.feed(port.read(port.in_waiting or 1)):
                        values = list(frame) + [""] * (len(BENCH_FIELDS) - len(frame))
                        if len(frame) > len(FIELDS) and frame[len(FIELDS) + 1] < 0:
                            values[len(FIELDS):len(BENCH_FIELDS) - 1] = ("", "", "")
                        writer.writerow(values)
                        count += 1
            except KeyboardInterrupt:
                pass
    if count == 0:
        sizes = ", ".join(f"{size} 字节 × {count}"
                          for size, count in decoder.payload_sizes.most_common(3))
        detail = f"收到 {decoder.byte_count} 字节，帧载荷 {sizes or '无法确认'}"
        raise ValueError(f"未收到连续的相机台架帧（{detail}）。{args.csv} 只有表头")
    print(f"已记录 {count} 帧到 {args.csv}")


def load_capture(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        if reader.fieldnames is None or not set(FIELDS).issubset(reader.fieldnames):
            raise ValueError("CSV 缺少 18 路录波的列名")
        for row in reader:
            try:
                values = tuple(float(row[name]) for name in FIELDS)
            except (TypeError, ValueError) as error:
                raise ValueError(f"CSV 第 {reader.line_num} 行有无效数值") from error
            if not valid_frame(values):
                raise ValueError(f"CSV 第 {reader.line_num} 行有无效遥测")
            yield dict(zip(FIELDS, values))


def check_window(rows):
    if any(not row["armed"] or not row["following"] for row in rows):
        raise ValueError("录波窗口内电机解除使能或丢失视觉跟随")
    if any(not 0 < current["time_ms"] - prev["time_ms"] <= MAX_GAP_MS
           for prev, current in zip(rows, rows[1:])):
        raise ValueError("录波窗口内板端时间跳变或缺帧")
    initial = tuple(rows[0][key] for key in GAINS)
    if any(tuple(row[key] for key in GAINS) != initial for row in rows[1:]):
        raise ValueError("录波窗口内增益发生变化")


def find_response(rows, command, feedback, args):
    """Find a commanded transition with enough quiet prehistory."""
    first = 0
    for i, sample in enumerate(rows):
        if not sample["armed"] or not sample["following"]:
            first = i + 1
            continue
        earliest = sample["time_ms"] - args.pre * 1000
        while first + 1 < i and rows[first + 1]["time_ms"] <= earliest:
            first += 1
        if first >= i or rows[first]["time_ms"] > earliest:
            continue
        baseline = rows[first:i]
        commands = [row[command] for row in baseline]
        actual = [row[feedback] for row in baseline]
        if max(commands) - min(commands) > args.command_tol:
            continue
        if max(actual) - min(actual) > args.tol:
            continue
        base_command = median(commands)
        if abs(sample[command] - base_command) <= args.min_step / 2:
            continue
        end_ms = sample["time_ms"] + args.window * 1000
        for end in range(i + 1, len(rows)):
            if rows[end]["time_ms"] >= end_ms:
                return baseline, rows[i:end + 1], base_command
        raise ValueError("发现目标变化，但变化后的录波时长不足")
    raise ValueError("未找到稳定基线后的目标变化")


def score_response(rows, args):
    if args.loop == "angle":
        command, reference, feedback, units = "goal_deg", "reference_deg", "pitch_deg", "deg"
    else:
        command, reference, feedback, units = "speed_ref_dps", "speed_ref_dps", "gyro_dps", "deg/s"
    baseline, response, base_command = find_response(rows, command, feedback, args)
    check_window(baseline + response)

    end_ms = response[-1]["time_ms"]
    tail_start = next(i for i in range(len(response) - 1, -1, -1)
                      if response[i]["time_ms"] <= end_ms - args.dwell * 1000)
    tail = response[tail_start:]
    target = median(row[command] for row in tail)
    step = target - base_command
    if abs(step) < args.min_step:
        raise ValueError("变化后的目标幅度不足")
    if any(abs(row[key] - target) > args.command_tol
           for row in tail for key in {command, reference}):
        raise ValueError("窗口结束时目标和实际参考尚未保持在同一平台")

    direction = math.copysign(1, step)
    # A ramp toward the final target is allowed. A reversal or another
    # command beyond that target is not the same test input.
    furthest = 0.0
    for row in response:
        progress = direction * (row[command] - base_command)
        if progress < furthest - args.command_tol or progress > abs(step) + args.command_tol:
            raise ValueError("目标在窗口内反转或超过最终平台")
        furthest = max(furthest, progress)

    peak_overshoot = max(0, max(direction * (row[feedback] - target) for row in response))
    band_start = len(response) - 1
    while band_start >= 0 and all(
            abs(response[band_start][key] - target) <= tol
            for key, tol in ((feedback, args.tol), (reference, args.command_tol))):
        band_start -= 1
    band_start += 1
    start_ms = response[0]["time_ms"]
    settling_s = None
    if (band_start < len(response)
            and end_ms - response[band_start]["time_ms"] >= args.dwell * 1000):
        settling_s = (response[band_start]["time_ms"] - start_ms) / 1000
    tracking_iae = math.fsum(
        (abs(a[reference] - a[feedback]) + abs(b[reference] - b[feedback]))
        * (b["time_ms"] - a["time_ms"]) / 2000
        for a, b in zip(response, response[1:])
    )
    return {
        "loop": args.loop,
        "units": units,
        "command": command,
        "reference": reference,
        "feedback": feedback,
        "start_ms": start_ms,
        "end_ms": end_ms,
        "baseline_command": base_command,
        "target": target,
        "step": step,
        "samples": len(response),
        "overshoot_pct": 100 * peak_overshoot / abs(step),
        "steady_error": target - median(row[feedback] for row in tail),
        "settling_s": settling_s,
        "tracking_iae": tracking_iae,
        "peak_abs_can_command": max(abs(row["can_output"]) for row in response),
        "gains": {key: baseline[0][key] for key in GAINS},
    }


def positive_number(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("需要有限的正数")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    record = commands.add_parser("capture", help="录制相机台架串口遥测")
    record.add_argument("port")
    record.add_argument("csv", type=Path)
    record.add_argument("--seconds", type=positive_number, default=8)

    score = commands.add_parser("score", help="从录波中提取并评分一个手动响应")
    score.add_argument("csv", type=Path)
    score.add_argument("--loop", choices=("angle", "speed"), default="angle")
    score.add_argument("--pre", type=positive_number, default=0.4, help="基线窗口，秒")
    score.add_argument("--window", type=positive_number, default=1.5, help="响应窗口，秒")
    score.add_argument("--dwell", type=positive_number, default=0.25, help="确认稳定的连续时长，秒")
    score.add_argument("--min-step", type=positive_number, help="最小指令变化量")
    score.add_argument("--tol", type=positive_number, help="反馈稳定容差")
    score.add_argument("--command-tol", type=positive_number, help="参考平台稳定容差")
    args = parser.parse_args()
    try:
        if args.mode == "capture":
            capture(args)
        else:
            if args.dwell >= args.window:
                raise ValueError("稳定确认时长须小于响应窗口")
            min_step, tol, command_tol = (0.75, 0.2, 0.15) if args.loop == "angle" else (3, 1, 0.8)
            args.min_step = args.min_step or min_step
            args.tol = args.tol or tol
            args.command_tol = args.command_tol or command_tol
            if args.command_tol >= args.min_step / 2:
                raise ValueError("参考平台稳定容差须小于最小指令变化量的一半")
            report = score_response(list(load_capture(args.csv)), args)
            print(json.dumps(report, indent=2, allow_nan=False))
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
