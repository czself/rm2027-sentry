"""Extract settled Pitch samples and fit gravity compensation with extension springs."""

import argparse
from bisect import bisect_right
from collections import defaultdict
import csv
import json
import math
from statistics import median
import sys

from camera_pitch_capture import MAX_GAP_MS


HOLD_FIELDS = ("direction", "angle_deg", "current_raw", "temperature_c", "motor_angle_deg")
DIRECTIONS = ("increasing", "decreasing")


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("数值必须有限")
    return result


def hold_sample(path, args):
    fields = ("time_ms", "armed", "pitch_deg", "gyro_dps", "can_output",
              "motor_current_raw", "motor_temperature_c", "motor_angle_deg")
    with open(path, encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        if not set(fields).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path} 缺少相机台架录波列")
        rows = list(reader)
    if not rows:
        raise ValueError(f"{path} 没有采样")
    low, high = args.safe_range
    if any(not low <= number(row["pitch_deg"]) <= high for row in rows):
        raise ValueError(f"{path} 录波期间越出试验角窗")

    end = number(rows[-1]["time_ms"])
    start = end - 1000 * args.seconds
    window = []
    for row in reversed(rows):
        if number(row["time_ms"]) < start:
            break
        if any(not row[key] for key in fields[-3:]):
            raise ValueError(f"{path} 稳态窗口缺少电机反馈，检查固件版本或电机在线状态")
        window.append([number(row[key]) for key in fields])
    window.reverse()
    if not window or window[0][0] - start > MAX_GAP_MS or any(
            not 0 < b[0] - a[0] <= MAX_GAP_MS for a, b in zip(window, window[1:])):
        raise ValueError(f"{path} 稳态窗口过短或时间戳断档")
    _, armed, angles, speed, drive, currents, temperatures, motor_angles = zip(*window)
    if any(value != 1 for value in armed):
        raise ValueError(f"{path} 稳态窗口解除使能")
    if max(map(abs, speed)) > args.max_speed or any(
            max(series) - min(series) > args.max_span for series in (angles, motor_angles)):
        raise ValueError(f"{path} 稳态窗口仍在运动")
    if max(map(abs, drive)) >= 8000:
        raise ValueError(f"{path} 稳态窗口内相机台架电压给定饱和")
    if max(currents) > 32767 or min(currents) < -32768 or min(temperatures) < 0:
        raise ValueError(f"{path} 稳态窗口内电机反馈无效")
    return args.direction, median(angles), median(currents), median(temperatures), median(motor_angles)


def read_traces(paths, limits, calibration):
    traces = {direction: defaultdict(list) for direction in DIRECTIONS}
    feedback_field = None
    for path in paths:
        with open(path, encoding="utf-8-sig", newline="") as source:
            reader = csv.DictReader(source)
            headers = set(reader.fieldnames or ())
            field = "torque_nm" if "torque_nm" in headers else "current_raw"
            if not {"direction", "angle_deg", field}.issubset(headers):
                raise ValueError(f"{path} 缺少 direction、angle_deg 和力矩/原始电流列")
            if feedback_field not in (None, field):
                raise ValueError("本轮 CSV 须统一使用 torque_nm 或 current_raw")
            feedback_field = field
            for row in reader:
                try:
                    direction = row["direction"]
                    angle = number(row["angle_deg"])
                    load = number(row[field])
                    if direction not in traces or not limits[0] <= angle <= limits[1]:
                        raise ValueError("方向无效或角度超出试验角窗")
                    if field == "current_raw" and calibration is not None:
                        gain, zero = calibration
                        load = number(gain * (load - zero))
                    traces[direction][angle].append(load)
                except (TypeError, ValueError) as error:
                    raise ValueError(f"{path} 第 {reader.line_num} 行：{error}") from error
    unit = "N*m" if feedback_field == "torque_nm" or calibration is not None else "count"
    points = [sorted((angle, median(values)) for angle, values in trace.items())
              for trace in traces.values()]
    if min(map(len, points)) < 5:
        raise ValueError("每个接近方向至少需要 5 个不同角度的稳态样本")
    return points, unit


def interpolate(trace, angle):
    index = min(bisect_right(trace, (angle, math.inf)), len(trace) - 1)
    a0, y0 = trace[index - 1]
    a1, y1 = trace[index]
    return y0 + (y1 - y0) * (angle - a0) / (a1 - a0)


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values))


def fit_two_columns(first, second, load, nonnegative=False):
    uu = sum(u * u for u in first)
    vv = sum(v * v for v in second)
    uv = sum(u * v for u, v in zip(first, second))
    uy = sum(u * y for u, y in zip(first, load))
    vy = sum(v * y for v, y in zip(second, load))
    determinant = uu * vv - uv * uv
    solutions = []
    if determinant > 1e-12 * uu * vv:
        result = ((uy * vv - vy * uv) / determinant, (vy * uu - uy * uv) / determinant)
        if not nonnegative or min(result) >= 0:
            solutions.append(result)
    if nonnegative:
        solutions.extend(((max(0.0, uy / uu) if uu else 0.0, 0.0),
                          (0.0, max(0.0, vy / vv) if vv else 0.0)))
    if not solutions:
        raise ValueError("角度覆盖过窄，无法稳定分辨正弦和余弦分量")
    return min(solutions, key=lambda p: sum((u * p[0] + v * p[1] - y) ** 2
                                            for u, v, y in zip(first, second, load)))


def spring_geometry(args, angles):
    fixed_x, fixed_y = args.fixed
    moving_x, moving_y = args.moving
    if not math.hypot(fixed_x, fixed_y) or not math.hypot(moving_x, moving_y):
        raise ValueError("挂点在转轴上，拉簧无法产生补偿力矩")

    def geometry(angle):
        theta = math.radians(angle - args.hook_angle)
        x = moving_x * math.cos(theta) - moving_y * math.sin(theta)
        y = moving_x * math.sin(theta) + moving_y * math.cos(theta)
        length = math.hypot(fixed_x - x, fixed_y - y, args.axial_offset)
        if length < 1e-6:
            raise ValueError("试验角窗内两挂点重合")
        lever = (x * fixed_y - y * fixed_x) / (1000 * length)
        return length, lever

    low, high = args.working_range or args.safe_range
    phase = args.hook_angle + math.degrees(math.atan2(fixed_y, fixed_x)
                                           - math.atan2(moving_y, moving_x))
    first = math.ceil((low - phase) / 180)
    last = math.floor((high - phase) / 180)
    dead_centers = [phase + 180 * turn for turn in range(first, last + 1)]
    lengths = [geometry(angle)[0] for angle in (low, high, *dead_centers)]
    return min(lengths), max(lengths), dead_centers, list(map(geometry, angles))


def fit_springs(args, angles, load):
    shortest, longest, dead_centers, geometry = spring_geometry(args, angles)
    travel = longest - shortest
    if travel < 1e-6:
        raise ValueError("挂距在试验角窗内没有可拟合的行程")
    leverage = [args.spring_count * lever for _, lever in geometry]
    fraction = [(length - shortest) / travel for length, _ in geometry]
    base = [lever * args.min_tension for lever in leverage]
    excess, rise = fit_two_columns(leverage, [r * u for r, u in zip(fraction, leverage)],
                                   [y - b for y, b in zip(load, base)], nonnegative=True)
    preload = args.min_tension + excess
    residuals = [y - u * (preload + rise * r) for y, u, r in zip(load, leverage, fraction)]
    return {
        "spring_count": args.spring_count,
        "geometry_angle_deg": args.working_range or args.safe_range,
        "hook_distance_mm": [shortest, longest],
        "travel_mm_per_spring": travel,
        "stiffness_n_per_mm_per_spring": rise / travel,
        "tension_at_shortest_n_per_spring": preload,
        "tension_at_longest_n_per_spring": preload + rise,
        "dead_center_angles_deg": dead_centers,
        "residual_rms_nm": rms(residuals),
        "residual_peak_nm": max(map(abs, residuals)),
    }, residuals


def fit(args):
    traces, unit = read_traces(args.csv, args.safe_range, args.calibration)
    low = max(trace[0][0] for trace in traces)
    high = min(trace[-1][0] for trace in traces)
    if low >= high or any(sum(low <= angle <= high for angle, _ in trace) < 4 for trace in traces):
        raise ValueError("两个方向共同覆盖的角度点太少")
    angles = [low + (high - low) * step / 40 for step in range(41)]
    increasing, decreasing = [[interpolate(trace, angle) for angle in angles] for trace in traces]
    load = [(a + b) / 2 for a, b in zip(increasing, decreasing)]
    friction = [(a - b) / 2 for a, b in zip(increasing, decreasing)]
    cosines = [math.cos(math.radians(angle)) for angle in angles]
    sines = [math.sin(math.radians(angle)) for angle in angles]
    cosine, sine = fit_two_columns(cosines, sines, load)
    report = {
        "feedback_unit": unit,
        "sample_window_deg": args.safe_range,
        "measured_overlap_deg": [low, high],
        "steady_angles_per_direction": list(map(len, traces)),
        "gravity_fit": {"cosine": cosine, "sine": sine,
                        "rms_error": rms([y - cosine * c - sine * s
                                          for y, c, s in zip(load, cosines, sines)])},
        "hysteresis_half_width_rms": rms(friction),
        "uncompensated_load_rms": rms(load),
        "uncompensated_load_peak": max(map(abs, load)),
    }
    residuals = [None] * len(angles)
    if args.fixed is not None:
        if unit != "N*m":
            raise ValueError("弹簧选型需要 torque_nm 或带符号的 --calibration")
        report["springs"], residuals = fit_springs(args, angles, load)
    report["curve"] = [{"angle_deg": angle, "increasing": a, "decreasing": b,
                        "holding_load": mid, "residual_nm": residual}
                       for angle, a, b, mid, residual in zip(angles, increasing, decreasing,
                                                             load, residuals)]
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    hold = commands.add_parser("hold", help="从每份台架录波末尾提取一个稳态点")
    hold.add_argument("direction", choices=DIRECTIONS)
    hold.add_argument("csv", nargs="+")
    hold.add_argument("--seconds", type=number, default=0.6)
    hold.add_argument("--max-speed", type=number, default=2.0)
    hold.add_argument("--max-span", type=number, default=0.2)
    fit_cmd = commands.add_parser("fit", help="拟合负载曲线和可选的拉簧参数")
    fit_cmd.add_argument("csv", nargs="+")
    fit_cmd.add_argument("--calibration", type=number, nargs=2, metavar=("NM_PER_COUNT", "ZERO_COUNT"))
    fit_cmd.add_argument("--fixed", type=number, nargs=2, metavar=("X_MM", "Y_MM"))
    fit_cmd.add_argument("--moving", type=number, nargs=2, metavar=("X_MM", "Y_MM"))
    fit_cmd.add_argument("--hook-angle", type=number, default=0.0)
    fit_cmd.add_argument("--axial-offset", type=number, default=0.0)
    fit_cmd.add_argument("--working-range", type=number, nargs=2, metavar=("MIN_DEG", "MAX_DEG"))
    fit_cmd.add_argument("--spring-count", type=int, choices=(1, 2), default=2)
    fit_cmd.add_argument("--min-tension", type=number, default=0.0)
    for command in (hold, fit_cmd):
        command.add_argument("--safe-range", required=True, nargs=2, type=number,
                             metavar=("MIN_DEG", "MAX_DEG"))
    args = parser.parse_args()
    try:
        low, high = args.safe_range
        if not 0 < high - low <= 180:
            raise ValueError("试验角窗须严格递增且总行程不大于 180°")
        if args.mode == "hold":
            if args.seconds <= MAX_GAP_MS / 1000 or min(args.max_speed, args.max_span) <= 0:
                raise ValueError("稳态窗口或筛选阈值无效")
            samples = [hold_sample(path, args) for path in args.csv]
            writer = csv.writer(sys.stdout)
            writer.writerow(HOLD_FIELDS)
            writer.writerows(samples)
        else:
            if (args.fixed is None) != (args.moving is None):
                raise ValueError("请同时提供固定挂点和随动挂点")
            if args.calibration is not None and args.calibration[0] == 0:
                raise ValueError("力矩换算比例不能为零")
            if args.min_tension < 0:
                raise ValueError("最短安装长度处的张力下限不能为负")
            if args.working_range is not None:
                work_low, work_high = args.working_range
                if args.fixed is None or not work_low <= low < high <= work_high or work_high - work_low > 180:
                    raise ValueError("工作角窗须与挂点坐标一起提供，覆盖试验角窗且总行程不大于 180°")
            print(json.dumps(fit(args), indent=2, allow_nan=False))
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
