"""Offline illustration only. Loads logged XY and generates sample match observations."""

import csv
import math
from pathlib import Path

from .arena import Arena
from .field import Vision
from .referee import RefereeSnapshot
from .runtime import Engine, World


def run_demo():
    arena = Arena.load()
    engine = Engine(arena)
    vision = Vision()
    previous = None
    print("离线示例 | 实测位置，模拟裁判、视觉和读卡 | 不连接 ROS 或串口")
    print(
        "记录时间    HP    底盘动作          战术目的             装甲状态          接替          本拍依据"
    )
    with Path(__file__).with_name("roundtrip_20261221.csv").open() as stream:
        for k, row in enumerate(csv.DictReader(stream)):
            t = float(row["time_s"])
            p = float(row["x_m"]), float(row["y_m"])
            stage = 3 if t < 3.1 else 4 if t < 49.6 else 5
            left = 300 - int(t - 3.1) if stage == 4 else 3 if stage == 3 else 0
            central = math.dist(p, arena.center) < 0.16
            supply = math.dist(p, arena.home) < 0.17
            hp = 400 - 10 * min(22, max(0, int((t - 4) * 1.5)))
            if t >= 28.8:
                hp = 140 + min(260, max(0, int((t - 47.5) * 10) * 10))
            shown = 22.5 <= t < 28.8
            vision.armors(t, ("3", "guard", "guard") if shown else ())
            vision.target(t, shown, "guard")
            r = RefereeSnapshot(
                game_type=4,
                stage=stage,
                round_id=1,
                robot_id=7,
                remaining_s=left,
                reported_remaining_s=left,
                hp=hp,
                max_hp=400,
                chassis_powered=True,
                gimbal_powered=True,
                shooter_powered=True,
                ammo=740,
                heat_limit=260,
                heat_17mm=100,
                buffer_j=50,
                ally_control=540,
                enemy_control=520,
                ally_infantry_hp=200,
                ally_heavy_hp=300,
                damage_diff=0,
                supply_card=supply,
                center_card=central,
                center_owner=1 if t >= 17 else 0,
                center_active=0 if t < 12 else 1 if t < 22 else 3,
                red_owner=0,
                red_active=0,
                blue_owner=0,
                blue_active=0,
                rfid_seq=1 + k // 3,
                event_seq=1 + k // 10,
                score_seq=1 + k // 3,
                ended=stage == 5,
            )
            d = engine.step(t, r, World(p, True, True, view=vision.read(t)))
            key = d.choice.action, d.tactics.objective, d.engagement, d.tactics.relay
            if key != previous:
                print(f"{t:5.1f}s    {hp:3d}   {key[0]:17} {key[1]:20} {key[2]:16} {key[3]:12} {d.reason}")
                previous = key
            if stage == 5:
                break
