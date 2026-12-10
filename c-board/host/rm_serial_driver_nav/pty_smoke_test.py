#!/usr/bin/env python3
"""rm_serial_driver 0xA6 发送的 pty 冒烟测试（不接触真实串口/底盘）。

在装有 ROS 2 Humble 与小主机工作空间的 shell 中运行：
  source /opt/ros/humble/setup.bash
  source ~/ros_ws/install/setup.bash
  python3 pty_smoke_test.py
"""

import os
import pty
import select
import signal
import struct
import subprocess
import threading
import time

NAV_HEADER = 0xA6
NAV_LEN = 20
NAV_FLAG_ENABLE = 1


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if (crc & 1) else crc >> 1
    return crc


def parse_nav(buf: bytes):
    frames = []
    while True:
        i = buf.find(bytes([NAV_HEADER]))
        if i < 0:
            return b"", frames
        buf = buf[i:]
        if len(buf) < NAV_LEN:
            return buf, frames
        if buf[1] != 0x10:
            buf = buf[1:]
            continue
        frame = buf[:NAV_LEN]
        if crc16(frame[:18]) != struct.unpack_from("<H", frame, 18)[0]:
            buf = buf[1:]
            continue
        flags, seq = struct.unpack_from("<HH", frame, 2)
        vx, vy, wz = struct.unpack_from("<fff", frame, 6)
        frames.append((flags, seq, vx, vy, wz))
        buf = buf[NAV_LEN:]
        return buf, frames


def main() -> int:
    master, slave = pty.openpty()
    slave_name = os.ttyname(slave)
    print("pty slave:", slave_name, flush=True)

    # 0x5A 全零遥测帧（协议文档向量），让接收线程保持工作
    telemetry = bytes([0x5A, 0x12] + [0] * 18 + [0xE5, 0xC8])

    node_log = open("/tmp/nav_pty_node.log", "w")
    node = subprocess.Popen(
        [
            "ros2", "run", "rm_serial_driver", "rm_serial_driver_node",
            "--ros-args",
            "-p", f"device_name:={slave_name}",
            "-p", "baud_rate:=921600",
            "-p", "flow_control:=none",
            "-p", "parity:=none",
            "-p", 'stop_bits:="1"',
            "-p", "nav_rate_hz:=50.0",
            "-p", "nav_enable:=true",
        ],
        stdout=node_log,
        stderr=subprocess.STDOUT,
    )

    stop = threading.Event()

    def feeder():
        while not stop.is_set():
            try:
                os.write(master, telemetry)
            except OSError:
                break
            time.sleep(0.02)

    threading.Thread(target=feeder, daemon=True).start()
    time.sleep(1.5)

    def read_for(seconds):
        buf = b""
        frames = []
        end = time.time() + seconds
        while time.time() < end:
            ready, _, _ = select.select([master], [], [], 0.05)
            if not ready:
                continue
            try:
                buf += os.read(master, 4096)
            except OSError:
                break
            buf, got = parse_nav(buf)
            frames.extend(got)
        return frames

    before = read_for(1.0)
    print("before cmd_vel: frames=%d flags=%s" % (
        len(before), sorted({f[0] for f in before})), flush=True)

    pub = subprocess.Popen(
        [
            "ros2", "topic", "pub", "--rate", "50", "/cmd_vel",
            "geometry_msgs/msg/Twist",
            "{linear: {x: 0.2, y: 0.1, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.3}}",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    after = read_for(1.2)
    pub.terminate()
    try:
        pub.wait(timeout=2)
    except subprocess.TimeoutExpired:
        pub.kill()

    print("after cmd_vel: frames=%d last=%s" % (
        len(after), after[-1] if after else None), flush=True)

    stop.set()
    node.send_signal(signal.SIGINT)
    try:
        node.wait(timeout=3)
    except subprocess.TimeoutExpired:
        node.kill()
    node_log.close()

    ok = (
        len(before) >= 20
        and all((f[0] & NAV_FLAG_ENABLE) != 0 for f in before)
        and len(after) >= 20
        and after
        and abs(after[-1][2] - 0.2) < 1e-3
        and abs(after[-1][3] - 0.1) < 1e-3
        and abs(after[-1][4] - 0.3) < 1e-3
    )
    print("RESULT", "PASS" if ok else "FAIL", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())