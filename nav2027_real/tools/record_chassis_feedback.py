#!/usr/bin/env python3
"""Short, read-only batch recorder for C-board chassis tuning/debug feedback.

Reuses motor_temperature.py's local CMSIS-DAP mem_ap transport, ELF image
checks and symbol layout.  No target writes, no halt, no stopping/stealing the
thermal service: an existing openocd process or a busy probe is an error exit.

The first part of the OpenOCD script validates and caches the five motor
pointers/type/init/daemon addresses once, derives one contiguous daemon block
from their address range, and then loops: per group it reads in this exact
order uwTick, snapshot words through wheel_ref end, last_power_scale,
fr/fl/br/bl speed word once each, yaw first four measure words, the five
daemons in one block, and uwTick again.  Host clock milliseconds are stamped
before the first read, around each wheel and yaw read, and after the last
read.  Nothing is printed inside a group; one complete GROUP line is emitted
after it.  The daemon block is an independent observation, not measurement
time.  Missing/non-finite reads or host/board spans over the unchanged 20 ms
limit invalidate the group; expired daemon deadlines invalidate freshness.

Usage:
    python3 tools/record_chassis_feedback.py --out feedback.jsonl \
        [--samples 50] [--interval-ms 20] [--max-group-span-ms 20] [--elf app.elf]
"""
import argparse
import json
import math
import os
import queue
import struct
import subprocess
import sys
import tempfile
import threading
import time

from motor_temperature import ELF, layout as motor_layout

MOTOR_ORDER = ("fr", "fl", "br", "bl", "yaw")
WHEEL_ORDER = ("fr", "fl", "br", "bl")
SCHEMA = "rm2027_chassis_feedback_v2"


def extended_layout(elf):
    """Reuse motor_temperature.layout and add chassis tuning/measure offsets."""
    base = motor_layout(elf)
    extra = {
        "snap": "&last_tuning_snapshot",
        "snap_size": "sizeof(ChassisTuningSnapshot)",
        "power_scale": "&last_power_scale",
        "yaw_error_rad": "&((ChassisTuningSnapshot*)0)->yaw_error_rad",
        "command_vx_m_s": "&((ChassisTuningSnapshot*)0)->command_vx_m_s",
        "command_vy_m_s": "&((ChassisTuningSnapshot*)0)->command_vy_m_s",
        "command_wz_rad_s": "&((ChassisTuningSnapshot*)0)->command_wz_rad_s",
        "filtered_vx_m_s": "&((ChassisTuningSnapshot*)0)->filtered_vx_m_s",
        "filtered_vy_m_s": "&((ChassisTuningSnapshot*)0)->filtered_vy_m_s",
        "filtered_wz_rad_s": "&((ChassisTuningSnapshot*)0)->filtered_wz_rad_s",
        "wheel_ref_rad_s": "&((ChassisTuningSnapshot*)0)->wheel_ref_rad_s",
        "measure_speed_off": "&((DJIMotorInstance*)0)->measure.speed_rad_s",
        "measure_ecd_off": "&((DJIMotorInstance*)0)->measure.ecd",
    }
    args = ["gdb-multiarch", "-q", "-nx", "-batch", "-iex", "set auto-load off", str(elf)]
    for key, value in extra.items():
        args += ["-ex", f'printf "{key} %u\\n", {value}']
    result = subprocess.run(args, timeout=5, capture_output=True, text=True, check=True)
    values = {}
    for line in result.stdout.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] in extra:
            values[parts[0]] = int(parts[1])
    if values.keys() != extra.keys():
        raise ValueError("ELF 缺少底盘快照/电机测量调试符号")
    out = dict(base)
    out.update(values)
    snap_fields = (
        "yaw_error_rad", "command_vx_m_s", "command_vy_m_s", "command_wz_rad_s",
        "filtered_vx_m_s", "filtered_vy_m_s", "filtered_wz_rad_s",
        "wheel_ref_rad_s",
    )
    for key in snap_fields:
        if out[key] % 4:
            raise ValueError("疑似结构体字段未按 4 字节对齐: " + key)
    if out["snap_size"] <= 0 or out["snap_size"] % 4:
        raise ValueError("ChassisTuningSnapshot 尺寸无效")
    if out["measure_speed_off"] % 4:
        raise ValueError("measure.speed_rad_s 未按 4 字节对齐")
    # Snapshot read ends at wheel_ref_rad_s[4] (dynamic per ELF layout).
    endpoint = out["wheel_ref_rad_s"] + 4 * 4
    if endpoint % 4 or endpoint > out["snap_size"]:
        raise ValueError("wheel_ref_rad_s 在快照中的范围无效")
    out["snap_words_used"] = endpoint // 4
    speed_word = out["measure_speed_off"] // 4
    ecd_word = out["measure_ecd_off"] // 4
    if speed_word >= 4 or ecd_word >= 4:
        raise ValueError("yaw 前四 word 不足覆盖 ecd/speed_rad_s")
    return out


def image_checks(elf):
    """Same ELF image comparison used by motor_temperature.reader_script."""
    with tempfile.TemporaryDirectory() as tmp:
        binary = os.path.join(tmp, "app.bin")
        subprocess.run(
            ["arm-none-eabi-objcopy", "-O", "binary", str(elf), binary],
            timeout=5, capture_output=True, check=True)
        image = open(binary, "rb").read()
    words = []
    for offset in (0, len(image) // 8 * 4, (len(image) - 8) & ~3):
        for n, value in enumerate(struct.unpack_from("<II", image, offset)):
            address = 0x08000000 + offset + 4 * n
            words.append(
                f'if {{[read_memory {address} 32 1] != {value}}} {{error "ELF_MISMATCH"}}')
    return "\n".join(words)


def build_openocd_script(elf, samples, interval_ms, layout=None):
    v = layout or extended_layout(elf)
    d_off = {}
    for key in ("timeout_ms", "deadline_ms", "has_feed", "offline_notified", "owner"):
        raw = v[key]
        if raw % 4 or raw >= v["dstride"]:
            raise ValueError("无法解析 DaemonInstance 字段布局: " + key)
        d_off[key] = raw // 4
    if v["dstride"] % 4:
        raise ValueError("DaemonInstance 尺寸未按 4 字节对齐")
    daemon_words = v["dstride"] // 4
    snap_words = v["snap_words_used"]
    speed_off = v["measure_speed_off"]
    motor_types = {name: v.get("M3508" if name != "yaw" else "GM6020")
                   for name in MOTOR_ORDER}
    if any(val is None for val in motor_types.values()):
        raise ValueError("ELF 缺少电机类型常量 M3508/GM6020")

    pool, pool_end = int(v["pool"]), int(v["pool"]) + int(v["size"])
    daemons = int(v["daemons"])
    daemons_end = daemons + int(v["dsize"])
    stride, dstride = int(v["stride"]), int(v["dstride"])
    kind_off, init_off = int(v["kind"]), int(v["init"])
    daemon_off = int(v["daemon"])

    cache_lines = []
    for name in MOTOR_ORDER:
        cache_lines.append(f"""
set c_{name}_ok 0
set c_{name}_ptr 0
set c_{name}_dptr 0
set p [read_memory {int(v[name])} 32 1]
if {{$p >= {pool} && $p < {pool_end} && (($p - {pool}) % {stride}) == 0}} {{
    if {{[read_memory [expr {{$p + {kind_off}}}] 8 1] == {int(motor_types[name])}}} {{
        if {{[read_memory [expr {{$p + {init_off}}}] 8 1] != 0}} {{
            set d [read_memory [expr {{$p + {daemon_off}}}] 32 1]
            if {{$d >= {daemons} && $d < {daemons_end} && (($d - {daemons}) % {dstride}) == 0}} {{
                set c_{name}_ok 1
                set c_{name}_ptr $p
                set c_{name}_dptr $d
            }}
        }}
    }}
}}
""")

    def daemon_extract(name):
        return f"""
set {name}_owner_ok 0
set {name}_has_feed 0
set {name}_offline 0
set {name}_tmo -1
set {name}_ddl -1
if {{$c_{name}_ok}} {{
    set base $c_{name}_didx
    set {name}_tmo [lindex $dblk [expr {{$base + {d_off["timeout_ms"]}}}]]
    set {name}_ddl [lindex $dblk [expr {{$base + {d_off["deadline_ms"]}}}]]
    set {name}_offline [lindex $dblk [expr {{$base + {d_off["offline_notified"]}}}]]
    set {name}_has_feed [lindex $dblk [expr {{$base + {d_off["has_feed"]}}}]]
    set {name}_owner [lindex $dblk [expr {{$base + {d_off["owner"]}}}]]
    if {{${name}_owner == $c_{name}_ptr}} {{ set {name}_owner_ok 1 }}
}}
"""

    daemon_setup = []
    for name in MOTOR_ORDER:
        daemon_setup.append(f"set c_{name}_didx 0")
    daemon_setup.append("""
set dblock_start 0
set dblock_max 0
set dblock_count 0
foreach d [list $c_fr_dptr $c_fl_dptr $c_br_dptr $c_bl_dptr $c_yaw_dptr] {
    if {$d != 0} {
        if {$dblock_count == 0 || $d < $dblock_start} { set dblock_start $d }
        if {$dblock_count == 0 || $d > $dblock_max} { set dblock_max $d }
        incr dblock_count
    }
}
set dblock_words 0
if {$dblock_count > 0} {
    set dblock_words [expr {($dblock_max - $dblock_start + DSTRIDE) / 4}]
""".replace("DSTRIDE", str(dstride)))
    for name in MOTOR_ORDER:
        daemon_setup.append(
            f"    if {{$c_{name}_ok}} {{ set c_{name}_didx [expr {{($c_{name}_dptr - $dblock_start) / 4}}] }}")
    daemon_setup.append("}")
    daemon_extracts = "".join(daemon_extract(name) for name in MOTOR_ORDER)

    wheel_reads = []
    for name in WHEEL_ORDER:
        wheel_reads.append(f"""
    set c_{name}0 [clock milliseconds]
    set {name}_speed -1
    if {{$c_{name}_ok}} {{ set {name}_speed [read_memory [expr {{$c_{name}_ptr + {speed_off}}}] 32 1] }}
    set c_{name}1 [clock milliseconds]
""")

    tail_fields = []
    for name in MOTOR_ORDER:
        tail_fields.append(
            f" [expr {{$c_{name}_ok}}] ${name}_owner_ok ${name}_has_feed "
            f"${name}_offline ${name}_tmo ${name}_ddl")

    script = """
transport select swd
adapter speed 2000
gdb_port disabled
telnet_port disabled
tcl_port disabled
swd newdap chip cpu -expected-id 0x2ba01477
dap create chip.dap -chain-position chip.cpu
target create chip.mem mem_ap -dap chip.dap -ap-num 0
init
adapter speed 8000
__CHECKS__
__CACHE__
__DAEMON_SETUP__
set first_tick -1
set last_tick -1
for {set i 0} {$i < __SAMPLES__} {incr i} {
    set c_start [clock milliseconds]
    set t0 [read_memory __TICK__ 32 1]
    set snap [read_memory __SNAP__ 32 __SNAP_WORDS__]
    set power [read_memory __POWER__ 32 1]
__WHEEL_READS__
    set c_yaw0 [clock milliseconds]
    set yw {-1 -1 -1 -1}
    if {$c_yaw_ok} { set yw [read_memory $c_yaw_ptr 32 4] }
    set c_yaw1 [clock milliseconds]
    set dblk {}
    if {$dblock_words > 0} { set dblk [read_memory $dblock_start 32 $dblock_words] }
    set t1 [read_memory __TICK__ 32 1]
    set c_end [clock milliseconds]
__DAEMON_EXTRACTS__
    set line "GROUP $i $t0 $t1 $c_start $c_end"
    append line " $c_fr0 $c_fr1 $c_fl0 $c_fl1 $c_br0 $c_br1 $c_bl0 $c_bl1 $c_yaw0 $c_yaw1"
    append line " $c_fr_ok $fr_speed $c_fl_ok $fl_speed $c_br_ok $br_speed $c_bl_ok $bl_speed $c_yaw_ok [join $yw { }]"
    append line " [join $snap { }] $power $dblock_words [join $dblk { }]"
    append line "__TAIL__"
    puts $line
    flush stdout
    if {$i == 0} { set first_tick $t0 }
    set last_tick $t1
    if {$i < __SAMPLES__ - 1} { sleep __INTERVAL__ }
}
if {$last_tick == $first_tick} { error "TICK_STOPPED" }
echo "SAMPLING_DONE"
shutdown
"""
    replacements = {
        "__CHECKS__": image_checks(elf),
        "__CACHE__": "".join(cache_lines),
        "__DAEMON_SETUP__": "\n".join(daemon_setup),
        "__WHEEL_READS__": "".join(wheel_reads),
        "__DAEMON_EXTRACTS__": daemon_extracts,
        "__TAIL__": "".join(tail_fields),
        "__SAMPLES__": str(int(samples)),
        "__TICK__": str(int(v["tick"])),
        "__SNAP__": str(int(v["snap"])),
        "__SNAP_WORDS__": str(snap_words),
        "__POWER__": str(int(v["power_scale"])),
        "__INTERVAL__": str(int(interval_ms)),
    }
    for key, value in replacements.items():
        script = script.replace(key, value)
    return script


def _existing_openocd_pids():
    pids = []
    me = os.getpid()
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == me:
            continue
        try:
            raw = open(f"/proc/{entry}/cmdline", "rb").read().split(b"\0")
        except OSError:
            continue
        if raw and os.path.basename(raw[0].decode("utf-8", "ignore")) == "openocd":
            pids.append(int(entry))
    return pids


def _word_to_float(word):
    return struct.unpack("<f", struct.pack("<I", int(word) & 0xFFFFFFFF))[0]


def _mt(x):
    return None if x is None or int(x) < 0 else int(x)


def _extract_word(words, layout, field):
    off = layout[field]
    idx = off // 4
    shift = (off % 4) * 8
    if idx >= len(words):
        return None
    word = words[idx]
    if word is None or word < 0:
        return None
    return (word >> shift) & 0xFFFFFFFF


def parse_group_line(parts, layout):
    if len(parts) < 2 or parts[0] != "GROUP":
        raise ValueError("非法 GROUP 行")
    nwords = layout["snap_words_used"]
    idx = 1

    def take(count=1):
        nonlocal idx
        if idx + count > len(parts):
            raise ValueError("GROUP 行字段不足")
        chunk = parts[idx:idx + count]
        idx += count
        return chunk

    seq = int(take()[0], 0)
    tick_start = int(take()[0], 0)
    tick_end = int(take()[0], 0)
    c_start = int(take()[0], 0)
    c_end = int(take()[0], 0)
    read_times = {}
    for name in ("fr", "fl", "br", "bl", "yaw"):
        a = int(take()[0], 0)
        b = int(take()[0], 0)
        read_times[name] = {"start_ms": a, "end_ms": b, "span_ms": b - a}
    wheels = {}
    for name in WHEEL_ORDER:
        ok = int(take()[0], 0) != 0
        bits = int(take()[0], 0)
        wheels[name] = {"ok": ok, "speed_bits": bits}
    yaw_ok = int(take()[0], 0) != 0
    yaw_words = [int(x, 0) for x in take(4)]
    snap_words = [int(x, 0) for x in take(nwords)]
    power_word = int(take()[0], 0)
    dblk_n = int(take()[0], 0)
    if dblk_n < 0:
        raise ValueError("非法 daemon block 长度")
    dblk = [int(x, 0) for x in take(dblk_n)]
    daemons = {}
    for name in MOTOR_ORDER:
        cached = int(take()[0], 0) != 0
        owner_ok = int(take()[0], 0) != 0
        has_feed = int(take()[0], 0) != 0
        offline = int(take()[0], 0) != 0
        tmo = int(take()[0], 0)
        ddl = int(take()[0], 0)
        daemons[name] = {
            "cached_ok": cached, "owner_ok": owner_ok,
            "has_feed": has_feed, "offline": offline,
            "timeout_ms": tmo, "deadline_ms": ddl,
        }
    if idx != len(parts):
        raise ValueError("GROUP 行长度不匹配")

    raw_motors = {}
    for name in WHEEL_ORDER:
        w = wheels[name]
        d = daemons[name]
        ok = bool(w["ok"] and d["cached_ok"])
        raw_motors[name] = {
            "cached_ok": bool(d["cached_ok"]),
            "readable": ok and w["speed_bits"] >= 0,
            "daemon_valid": bool(d["cached_ok"] and d["owner_ok"] and
                                 d["has_feed"] and not d["offline"]),
            "owner_ok": d["owner_ok"], "has_feed": d["has_feed"],
            "offline": d["offline"],
            "timeout_ms": _mt(d["timeout_ms"]),
            "deadline_ms": _mt(d["deadline_ms"]),
            "speed_bits": w["speed_bits"] if ok and w["speed_bits"] >= 0 else None,
            "ecd": None,
        }
    d = daemons["yaw"]
    ok = bool(yaw_ok and d["cached_ok"])
    speed_bits = None
    ecd = None
    if ok and all(w >= 0 for w in yaw_words):
        sb = _extract_word(yaw_words, layout, "measure_speed_off")
        ew = _extract_word(yaw_words, layout, "measure_ecd_off")
        if sb is not None:
            speed_bits = sb
        if ew is not None:
            ecd = ew & 0xFFFF
    raw_motors["yaw"] = {
        "cached_ok": bool(d["cached_ok"]),
        "readable": bool(ok and speed_bits is not None and ecd is not None),
        "daemon_valid": bool(d["cached_ok"] and d["owner_ok"] and
                             d["has_feed"] and not d["offline"]),
        "owner_ok": d["owner_ok"], "has_feed": d["has_feed"],
        "offline": d["offline"],
        "timeout_ms": _mt(d["timeout_ms"]),
        "deadline_ms": _mt(d["deadline_ms"]),
        "speed_bits": speed_bits, "ecd": ecd,
    }
    return {
        "seq": seq, "tick_start": tick_start, "tick_end": tick_end,
        "wall_start_ms": c_start, "wall_end_ms": c_end,
        "read_times": read_times, "snap_words": snap_words,
        "power_word": power_word, "daemon_block_words": dblk_n,
        "motors": raw_motors,
    }


def _reason_for_motor(raw, tick_start, tick_end, elapsed_ms, tick_span_ok):
    if not raw["cached_ok"]:
        return "motor_cache_invalid", None, None, None
    if not raw["readable"]:
        return "measure_missing", None, None, None
    if not raw["daemon_valid"]:
        if not raw["owner_ok"]:
            return "daemon_owner_mismatch", None, None, None
        if not raw["has_feed"]:
            return "no_feed", None, None, None
        if raw["offline"]:
            return "offline_notified", None, None, None
        return "daemon_invalid", None, None, None
    tmo, ddl = raw["timeout_ms"], raw["deadline_ms"]
    if tmo is None or ddl is None or tmo <= 0 or tmo >= 0x80000000:
        return "timeout_invalid", None, None, None
    feed_tick = (ddl - tmo) & 0xFFFFFFFF
    feed_age = (tick_end - feed_tick) & 0xFFFFFFFF
    deadline_remaining = (ddl - tick_end) & 0xFFFFFFFF
    fresh_in_group = None
    if feed_age > 0x7FFFFFFF:
        return "feed_tick_wrap", feed_tick, feed_age, None
    if not tick_span_ok:
        return "group_tick_span_invalid", feed_tick, feed_age, None
    if feed_age >= tmo or deadline_remaining > 0x7FFFFFFF:
        return "deadline_expired", feed_tick, feed_age, None
    if elapsed_ms < 0x80000000:
        fresh_in_group = bool(((feed_tick - tick_start) & 0xFFFFFFFF) <= elapsed_ms)
    return None, feed_tick, feed_age, fresh_in_group


def build_record(seq, parsed, layout, max_span_ms):
    reasons = []
    tick_start, tick_end = parsed["tick_start"], parsed["tick_end"]
    tick_elapsed = (tick_end - tick_start) & 0xFFFFFFFF
    tick_span_ok = (tick_elapsed < 0x80000000 and
                    tick_elapsed <= max_span_ms)
    if tick_elapsed >= 0x80000000:
        reasons.append("uwTick_wrap")
    elif tick_elapsed > max_span_ms:
        reasons.append("uwTick_span_exceeds_max")
    wall_start, wall_end = parsed["wall_start_ms"], parsed["wall_end_ms"]
    wall_span = wall_end - wall_start
    if wall_span < 0:
        reasons.append("host_wall_range_invalid")
    elif wall_span > max_span_ms:
        reasons.append("host_wall_span_exceeds_max")
    for name, times in parsed["read_times"].items():
        if times["span_ms"] < 0 or times["end_ms"] < times["start_ms"]:
            reasons.append(name + "_read_range_invalid")
        elif times["span_ms"] > max_span_ms:
            reasons.append(name + "_read_span_exceeds_max")

    snapshot_out = None
    power_out = None
    words = parsed["snap_words"]
    if len(words) < layout["snap_words_used"]:
        reasons.append("short_snapshot_read")
    else:
        def snap_float(field):
            word = words[layout[field] // 4]
            val = _word_to_float(word)
            return val if math.isfinite(val) else None
        fields = ("yaw_error_rad", "command_vx_m_s", "command_vy_m_s",
                  "command_wz_rad_s", "filtered_vx_m_s", "filtered_vy_m_s",
                  "filtered_wz_rad_s")
        snapshot_out = {f: snap_float(f) for f in fields}
        woff = layout["wheel_ref_rad_s"]
        wheel_names = ("fr", "fl", "br", "bl")
        snapshot_out["wheel_ref_rad_s"] = {}
        for idx, name in enumerate(wheel_names):
            val = _word_to_float(words[(woff + 4 * idx) // 4])
            snapshot_out["wheel_ref_rad_s"][name] = val if math.isfinite(val) else None
        power_val = _word_to_float(parsed["power_word"])
        power_out = power_val if math.isfinite(power_val) else None
        if power_out is None:
            reasons.append("last_power_scale_nonfinite")
        for key, val in snapshot_out.items():
            if key == "wheel_ref_rad_s":
                if any(v is None for v in val.values()):
                    reasons.append("snapshot_nonfinite")
            elif val is None:
                reasons.append("snapshot_nonfinite")

    motors_out = {}
    for name in MOTOR_ORDER:
        raw = parsed["motors"].get(name)
        if raw is None:
            motors_out[name] = {
                "valid": False, "readable": False, "speed_rad_s": None,
                **({"ecd": None} if name == "yaw" else {}),
                "reason": "motor_missing",
                "freshness": {
                    "fresh_in_group": None, "feed_tick_ms": None,
                    "feed_age_ms": None, "timeout_ms": None,
                    "deadline_ms": None, "deadline_remaining_ms": None,
                    "has_feed": False, "offline_notified": False},
            }
            reasons.append(name + "_invalid")
            continue
        reason, feed_tick, feed_age, fresh_in_group = _reason_for_motor(
            raw, tick_start, tick_end, tick_elapsed, tick_span_ok)
        speed = (_word_to_float(raw["speed_bits"])
                 if raw["speed_bits"] is not None else None)
        if speed is not None and not math.isfinite(speed):
            speed = None
            reason = reason or "speed_nonfinite"
        if name == "yaw":
            ecd = raw["ecd"]
            if ecd is None:
                reason = reason or "ecd_missing"
            elif not (0 <= ecd <= 8191):
                reason = reason or "ecd_out_of_range"
        valid = reason is None
        ddl = raw["deadline_ms"]
        deadline_remaining = ((ddl - tick_end) & 0xFFFFFFFF
                              if ddl is not None else None)
        tmo = raw["timeout_ms"]
        deadline_expired = bool(
            deadline_remaining is not None and
            (deadline_remaining == 0 or deadline_remaining > 0x7FFFFFFF or
             (feed_age is not None and tmo is not None and feed_age >= tmo)))
        entry = {
            "valid": valid, "readable": raw["readable"],
            "speed_rad_s": speed, "reason": reason,
            "freshness": {
                "fresh_in_group": fresh_in_group,
                "feed_tick_ms": feed_tick, "feed_age_ms": feed_age,
                "timeout_ms": tmo,
                "deadline_ms": ddl,
                "deadline_remaining_ms": deadline_remaining,
                "deadline_expired": deadline_expired,
                "has_feed": raw["has_feed"], "offline_notified": raw["offline"],
                "daemon_valid": raw["daemon_valid"],
                "owner_ok": raw["owner_ok"],
            },
        }
        if name == "yaw":
            entry["ecd"] = raw["ecd"]
        if not entry["valid"]:
            reasons.append(name + "_invalid")
        motors_out[name] = entry

    reasons = sorted(set(reasons))
    return {
        "schema": SCHEMA,
        "seq": seq,
        "valid": not reasons,
        "invalid_reasons": reasons,
        "uwTick": {
            "start": tick_start, "end": tick_end,
            "elapsed_ms": tick_elapsed if tick_elapsed < 0x80000000 else None,
        },
        "host": {
            "clock_source": "openocd clock milliseconds",
            "wall_start_ms": wall_start,
            "wall_end_ms": wall_end,
            "wall_span_ms": wall_span,
        },
        "read_times": {
            "group": {"start_ms": wall_start, "end_ms": wall_end,
                      "span_ms": wall_span},
            "motors": parsed["read_times"],
            "daemon_block": {
                "independent_observation": True,
                "used_as_measurement_time": False,
                "word_count": parsed["daemon_block_words"],
            },
        },
        "snapshot": snapshot_out,
        "last_power_scale": power_out,
        "motors": motors_out,
    }


def collect(args, out_path):
    pids = _existing_openocd_pids()
    if pids:
        raise OSError("探针占用：已有 openocd 进程 pid=%s；不抢占、不关闭温度服务"
                      % ",".join(str(p) for p in pids))
    elf = os.path.abspath(os.path.expanduser(args.elf))
    layout = extended_layout(elf)
    script = build_openocd_script(elf, args.samples, args.interval_ms, layout)
    cmd = ["openocd", "-f", "interface/cmsis-dap.cfg", "-c", script]
    proc = None
    output = []
    sampling_done = False
    groups_written = 0
    start_mono = time.monotonic()
    deadline = start_mono + max(10.0, args.samples *
                                max(args.interval_ms, 1) / 1000.0 + 10.0)
    try:
        proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1)
        lines = queue.Queue()

        def reader():
            try:
                for raw_line in proc.stdout:
                    lines.put(raw_line)
            finally:
                lines.put(None)

        threading.Thread(target=reader, daemon=True).start()
        out = open(out_path, "w", encoding="utf-8")
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise OSError("OpenOCD 采样超时；未重试")
                try:
                    line = lines.get(timeout=min(0.2, remaining))
                except queue.Empty:
                    continue
                if line is None:
                    break
                stripped = line.strip()
                output.append(stripped)
                if stripped == "SAMPLING_DONE":
                    sampling_done = True
                elif stripped.startswith("GROUP "):
                    parts = stripped.split()
                    parsed = parse_group_line(parts, layout)
                    record = build_record(parsed["seq"], parsed, layout,
                                          args.max_group_span_ms)
                    out.write(json.dumps(record, separators=(",", ":")) + "\n")
                    out.flush()
                    groups_written += 1
        finally:
            out.close()
        try:
            rc = proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                rc = proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                rc = proc.wait()
        if rc != 0 or not sampling_done or groups_written != args.samples:
            text = "\n".join(output)
            low = text.lower()
            if "elf_mismatch" in low:
                raise OSError("固件与 ELF 不匹配")
            if "tick_stopped" in low:
                raise OSError("C 板时钟停止")
            busy_markers = (
                "unable to open", "failed to open", "could not open",
                "busy", "libusb_error_access", "libusb_error_busy",
                "another process", "permission denied", "no device found",
                "unable to claim", "cmsis-dap",
            )
            if any(m in low for m in busy_markers):
                raise OSError("探针占用或无法打开 CMSIS-DAP；未抢占/未关闭温度服务")
            tail = " | ".join(output[-3:]) if output else "无输出"
            raise OSError("OpenOCD 采集失败 rc=%s groups=%d/%d: %s"
                          % (rc, groups_written, args.samples, tail))
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
    return groups_written


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, help="output JSONL path")
    ap.add_argument("--samples", type=int, default=50)
    ap.add_argument("--interval-ms", type=float, default=20.0)
    ap.add_argument("--max-group-span-ms", type=float, default=20.0,
                    help="max allowed host/uwTick group span before invalidation")
    ap.add_argument("--elf", default=str(ELF))
    args = ap.parse_args()
    if not (1 <= args.samples <= 10000):
        ap.error("--samples must be 1..10000")
    if not (math.isfinite(args.interval_ms) and 0 <= args.interval_ms <= 5000):
        ap.error("--interval-ms must be 0..5000")
    if not (math.isfinite(args.max_group_span_ms) and 0 < args.max_group_span_ms <= 20):
        ap.error("--max-group-span-ms must be in (0, 20]")
    try:
        written = collect(args, args.out)
        print(f"[record_chassis_feedback] wrote {written} groups to {args.out}",
              flush=True)
        return 0
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        print(f"[record_chassis_feedback] ERROR: {exc}", file=sys.stderr,
              flush=True)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
