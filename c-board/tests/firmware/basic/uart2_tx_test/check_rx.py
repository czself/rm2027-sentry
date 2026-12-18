"""Check the standalone UART2 diagnostic firmware using pyserial."""
import argparse
import re
import secrets
import time

import serial


def run(port):
    previous = None
    heartbeats = 0
    # Confirm the test image is running before sending any text.
    for _ in range(4):
        heartbeat = port.readline().split(b" ", 1)[0]
        if heartbeat in (b"[UART2_TX]", b"[UART2_RTOS]"):
            break
    else:
        raise RuntimeError("No UART2 test heartbeat")

    last_seq = None
    for index in range(100):
        data = f"PC-{index:03d}-{secrets.token_hex(16)}".encode()
        request = data + b"\r\n"
        if index % 10 == 0:
            port.write(request[:10])
            time.sleep(0.005)
            port.write(request[10:])
        else:
            port.write(request)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            line = port.readline()
            if line.startswith(heartbeat + b" "):
                if heartbeat == b"[UART2_RTOS]":
                    state = re.fullmatch(
                        rb"\[UART2_RTOS\] seq=(\d+) ms=\d+ imu=2 valid=1 "
                        rb"ypr_mdeg=-?\d+,-?\d+,-?\d+ err=0 lost=0 drops=0\r\n", line)
                    if not state:
                        raise RuntimeError(f"Unexpected RTOS status: {line!r}")
                    seq = int(state[1])
                    if last_seq is not None and seq != (last_seq + 1) % (2**32):
                        raise RuntimeError(f"Telemetry sequence gap: {last_seq} -> {seq}")
                    last_seq = seq
                heartbeats += 1
                continue
            if not line:
                continue
            match = re.fullmatch(rb"\[UART2_ACK\] rx=(\d+) errors=0 data=(.+)\r\n", line)
            if not match or match[2] != data:
                raise RuntimeError(f"Unexpected reply to {data!r}: {line!r}")
            counter = int(match[1])
            if previous is not None and counter != (previous + 1) % (2**32):
                raise RuntimeError(f"RX sequence gap: {previous} -> {counter}")
            previous = counter
            print(data.decode(), "->", line.decode().strip())
            break
        else:
            raise TimeoutError(f"No reply to {data!r}")
        time.sleep(0.05)
    if not heartbeats:
        raise RuntimeError("No periodic output during the replies")
    print(f"PASS: 100/100 replies, 10 split writes, {heartbeats} interleaved heartbeats")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    args = parser.parse_args()
    with serial.Serial(args.port, 921600, timeout=0.6, write_timeout=1, exclusive=True) as port:
        run(port)
