#!/usr/bin/env python3
"""Operator-side thermal monitor for the sentry. No ROS or motion publishers."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import select
import subprocess
import threading
import time

from motor_temperature import ELF, MOTORS, reader_script, sample


STATE = Path(os.environ.get('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}')) / 'rm2027-thermal.json'
NAMES = {'lidar': '雷达核心', **{key: name for key, (name, _) in MOTORS.items()}}
STALE, REMIND, HYSTERESIS = 7, 60, 3
# Livox MID-360 HMS IDs in the upper 16 bits. Ignore unrelated link warnings.
HMS_WARN = {0x0102, 0x0103}
HMS_HOT = {0x0111, 0x0112, 0x0114, 0x0115}


def hms_heat(codes):
    ids = {int(code, 16) >> 16 for code in codes}
    return 2 if ids & HMS_HOT else int(bool(ids & HMS_WARN))


def lidar_worker(events, host):
    # One SSH channel. Restart on lost data instead of replaying a stale sample.
    cmd = ['ssh', '-T', '-n', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3',
           '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2', '--', host,
           'cd ~/nav2027_real && exec python3 -u tools/livox_temperature.py --stream']
    while True:
        try:
            with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True) as proc:
                try:
                    while select.select([proc.stdout], [], [], STALE)[0]:
                        line = proc.stdout.readline()
                        if not line:
                            break
                        row = json.loads(line)
                        if 'error' in row:
                            events.put(('lidar', {}, row['error']))
                            continue
                        temp = float(row['core_temp_c'])
                        if not math.isfinite(temp):
                            raise ValueError('无效雷达温度')
                        events.put(('lidar', {'lidar': (temp, hms_heat(row.get('hms', [])))}, ''))
                finally:
                    if proc.poll() is None:
                        proc.kill()
            events.put(('lidar', {}, '小主机 SSH 或雷达数据流中断'))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            events.put(('lidar', {}, str(exc)))
        time.sleep(2)


def motor_worker(events, elf):
    script = stamp = None
    while True:
        start = time.monotonic()
        try:
            mtime = elf.stat().st_mtime_ns
            if stamp != mtime:
                script = reader_script(elf)
                stamp = mtime
            motors = sample(script)
            values = {key: (value, 0) for key, value in motors.items()}
            events.put(('motor', values, '电机 CAN 反馈缺失' if len(values) != len(MOTORS) else ''))
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            events.put(('motor', {}, str(exc)))
        time.sleep(max(0.2, 2 - (time.monotonic() - start)))


def heat_level(value, limits, previous, hms=0):
    warn, hot = limits
    if value >= hot or (previous == 2 and value > hot - HYSTERESIS):
        return 2
    if value >= warn or (previous and value > warn - HYSTERESIS):
        return max(1, hms)
    return hms


def notify(title, body, alarm):
    print(f'{datetime.now():%H:%M:%S} {title} {body}', flush=True)
    calls = [['notify-send', '-a', 'RM2027', '-u', 'critical' if alarm else 'normal',
              '-t', '15000', title, body]]
    if alarm:
        calls.append(['paplay', '/usr/share/sounds/freedesktop/stereo/dialog-warning.oga'])
    for cmd in calls:
        try:
            subprocess.run(cmd, timeout=2, check=True)
        except (OSError, subprocess.SubprocessError) as exc:
            print(f'通知渠道异常 {exc}', flush=True)


class Monitor:
    def __init__(self, lidar_limits, motor_limits):
        self.start = time.monotonic()
        self.limits = {'lidar': lidar_limits, 'motor': motor_limits}
        self.seen = {}
        self.levels = {}
        self.last_alarm = {}
        self.missing = set()
        self.rows = {key: {'status': '等待读数', 'c': None} for key in NAMES}

    def update(self, now, source=None, values=None, error=''):
        alerts, info = [], []
        for key, (value, hms) in (values or {}).items():
            self.seen[key] = now
            recovered = key in self.missing
            self.missing.discard(key)
            if recovered:
                info.append(NAMES[key] + '反馈已恢复')
            if key == 'loader':
                self.rows[key] = {'status': 'CAN 在线，无测温', 'c': None}
                continue
            old = self.levels.get(key, 0)
            level = heat_level(value, self.limits[source], old, hms)
            self.levels[key] = level
            status = ('正常', '温度预警', '高温告警')[level]
            self.rows[key] = {'status': status, 'c': value, 'hms_heat': hms}
            label = f'{NAMES[key]} {value:g}°C'
            if level and (recovered or level > old or now - self.last_alarm.get(key, 0) >= REMIND):
                alerts.append(f'{status} {label}' + ('，雷达 HMS 温度异常' if hms else ''))
                self.last_alarm[key] = now
            elif old and not level:
                info.append(f'温度已回落 {label}')
        for key in NAMES:
            if now - self.seen.get(key, self.start) >= STALE:
                self.rows[key] = {'status': '数据中断', 'c': None}
                if key not in self.missing:
                    alerts.append(NAMES[key] + '数据中断')
                    self.missing.add(key)
            elif source and (key == 'lidar') == (source == 'lidar') and key not in values:
                self.rows[key] = {'status': '暂未收到反馈', 'c': None}
        if alerts:
            notify('RM2027 温度监测告警', '，'.join(alerts) + (f'（{error}）' if error else ''), True)
        if info:
            notify('RM2027 温度监测恢复', '，'.join(info), False)

    def save(self):
        payload = {'time': datetime.now().isoformat(timespec='seconds'),
                   'monotonic': time.monotonic(), 'sensors': self.rows, 'limits_c': self.limits}
        temp = STATE.with_suffix('.tmp')
        temp.write_text(json.dumps(payload, ensure_ascii=False) + '\n')
        temp.replace(STATE)


def status():
    try:
        data = json.loads(STATE.read_text())
    except (OSError, ValueError):
        raise SystemExit('未找到实时温度，请检查 rm2027-thermal 服务')
    if not 0 <= time.monotonic() - data['monotonic'] < STALE:
        raise SystemExit('温度监测已中断，历史值不可用')
    print(data['time'])
    for key, row in data['sensors'].items():
        temp = '' if row['c'] is None else f"{row['c']:g}°C"
        print(NAMES[key], temp, row['status'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='myself@10.101.4.69')
    parser.add_argument('--elf', type=Path, default=ELF)
    parser.add_argument('--lidar', nargs=2, type=float, metavar=('WARN', 'HOT'), default=(65, 75))
    parser.add_argument('--motor', nargs=2, type=float, metavar=('WARN', 'HOT'), default=(70, 85))
    parser.add_argument('--status', action='store_true', help='show the current live readings')
    args = parser.parse_args()
    if args.status:
        return status()
    for warn, hot in (args.lidar, args.motor):
        if not (math.isfinite(warn) and math.isfinite(hot) and warn < hot):
            parser.error('预警阈值必须低于高温阈值')
    events = queue.Queue()
    monitor = Monitor(args.lidar, args.motor)
    for worker, arg in ((lidar_worker, args.host), (motor_worker, args.elf)):
        threading.Thread(target=worker, args=(events, arg), daemon=True).start()
    print(f'开始监测，雷达预警/高温 {args.lidar}°C，电机 {args.motor}°C', flush=True)
    while True:
        try:
            event = events.get(timeout=1)
        except queue.Empty:
            event = ()
        monitor.update(time.monotonic(), *event)
        monitor.save()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
