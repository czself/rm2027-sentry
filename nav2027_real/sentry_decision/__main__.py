"""Entry point for the RMUL decision node. Only --execute sends navigation goals."""

import argparse
import os
import termios
import tty
from contextlib import contextmanager, nullcontext

from .arena import DEFAULT_MAP, Arena


@contextmanager
def referee_port(path):
    # Dedicated PM User serial receiver, 115200 8N1. Never write a command.
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    try:
        attrs = termios.tcgetattr(fd)
        tty.setraw(fd, termios.TCSANOW)
        current = termios.tcgetattr(fd)
        current[2] = (current[2] & ~(termios.CSTOPB | termios.CRTSCTS)) | termios.CLOCAL | termios.CREAD
        current[4] = current[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, current)
        termios.tcflush(fd, termios.TCIFLUSH)
        try:
            yield fd
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
    finally:
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description="RMUL 2027 3V3 哨兵决策，默认只发布决策状态")
    parser.add_argument("--config", default=str(DEFAULT_MAP), help="本方实测 map 坐标与回补参数 JSON")
    src = parser.add_mutually_exclusive_group()
    src.add_argument("--port", help="独立裁判 User 口串口设备，115200 8N1")
    src.add_argument("--topic", default="/referee/raw", help="std_msgs/UInt8MultiArray 原始裁判帧话题")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="向已有 Nav2 提交本车目标，默认不发目标")
    mode.add_argument(
        "--demo", action="store_true", help="用红方实测位置和合成场况离线演示，不连接 ROS 或串口"
    )
    args = parser.parse_args()
    if args.demo:
        from .demo import run_demo

        run_demo()
        return
    from .node import run

    try:
        arena = Arena.load(args.config)
        with referee_port(args.port) if args.port else nullcontext() as fd:
            run(arena, args.execute, fd, args.topic)
    except (OSError, ValueError, KeyError, termios.error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
