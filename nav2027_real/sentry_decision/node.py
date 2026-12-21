"""ROS 2 Humble adapter for the existing Nav2 stack, no velocity publisher."""

import json
import math
import os
import time
from collections import deque
from dataclasses import asdict
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String, UInt8MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .field import Vision
from .navigation import Navigator, NavResult
from .referee import Referee
from .runtime import Engine, World, obstacles


class DecisionNode(Node):
    def __init__(self, arena, execute=False, fd=None, topic="/referee/raw", action="/navigate_to_pose"):
        super().__init__("sentry_decision")
        self.ref = Referee()
        self.engine = Engine(arena)
        self.vision = Vision()
        self.vision_epoch = None
        try:
            from auto_aim_interfaces.msg import Armors, Target
        except ImportError:
            self.get_logger().warning(
                "缺少 auto_aim_interfaces，装甲检测和跟踪标为未知，继续裁判与导航决策"
            )
        else:
            self.create_subscription(Armors, "/detector/armors", self.on_armors, qos_profile_sensor_data)
            self.create_subscription(Target, "/tracker/target", self.on_target, qos_profile_sensor_data)
        self.fd = fd
        if fd is None:
            self.create_subscription(UInt8MultiArray, topic, self.on_referee, 50)
        else:
            self.create_timer(0.02, self.on_serial)
        self.nav = Navigator(self, action) if execute else None
        self.interrupted = False
        if self.nav:
            self.create_service(Trigger, "~/rearm", self.rearm)
        self.tag = self.feedback = self.prev = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.status = self.create_publisher(String, "/sentry_decision/state", 10)
        self.active = self.healthy = False
        self.nav_stamp = self.health_stamp = self.scan_stamp = -math.inf
        self.scan_history = deque(maxlen=6)
        self.polygon_hit = False
        params = Path(__file__).resolve().parents[1] / "nav2/nav2_params_corridor_real.yaml"
        cm = yaml.safe_load(params.read_text())["collision_monitor"]["ros__parameters"]
        polygon = cm["PolygonStop"]
        points = polygon["points"]
        self.polygon = list(zip(points[::2], points[1::2]))
        self.max_points = polygon["max_points"]
        health = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/nav_active", self.on_nav, 10)
        self.create_subscription(Bool, "/gicp_healthy", self.on_health, health)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.update)
        self.get_logger().info(("执行模式" if execute else "影子模式，仅输出决策") + " · " + arena.name)

    def observation_time(self, msg):
        # Both perception topics copy the source image stamp. Callback time
        # would make queued frames look current, especially on camera restart.
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        return stamp * 1e-9 if stamp > 0 and -0.05 <= age <= 0.30 else None

    def on_armors(self, msg):
        stamp = self.observation_time(msg)
        if stamp is not None:
            self.vision.armors(stamp, (armor.number for armor in msg.armors))

    def on_target(self, msg):
        stamp = self.observation_time(msg)
        if stamp is not None:
            self.vision.target(stamp, msg.tracking, msg.id)

    def on_serial(self):
        try:
            raw = os.read(self.fd, 4096)
        except BlockingIOError:
            return
        except OSError as exc:
            self.get_logger().error(f"裁判串口中断 {exc}", throttle_duration_sec=2)
            return
        if raw:
            self.ref.feed(raw, time.monotonic())

    def on_referee(self, msg):
        self.ref.feed(bytes(msg.data), time.monotonic())

    def on_nav(self, msg):
        now = time.monotonic()
        if not msg.data or (self.active and now - self.nav_stamp >= 0.2):
            self.interrupt_goal(now)
        self.active = msg.data
        self.nav_stamp = now

    def on_health(self, msg):
        now = time.monotonic()
        if not msg.data or (self.healthy and now - self.health_stamp >= 0.3):
            self.interrupt_goal(now)
        self.healthy = msg.data
        self.health_stamp = now

    def interrupt_goal(self, now):
        if self.nav and self.nav.busy:
            self.interrupted = True
            self.nav.cancel(now)

    def rearm(self, request, response):
        reason = self.sensor_fault(time.monotonic())
        if self.nav.busy:
            reason = "等待旧目标终态"
        if not reason:
            self.interrupted = False
        response.success = not reason
        response.message = reason or "允许重新决策"
        return response

    def on_scan(self, msg):
        # The configured PolygonStop is convex and counter-clockwise in base_link.
        # Mirror it for a concise stop reason. collision_monitor remains downstream.
        if msg.header.frame_id != "base_link" or not msg.ranges:
            return
        now = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
        if not -0.1 <= age <= 0.4:
            return
        sampled = now - max(0.0, age)
        if self.scan_history and stamp.nanoseconds <= self.scan_history[-1][1].nanoseconds:
            return
        self.scan_stamp = sampled
        hits = 0
        near = []
        for i, d in enumerate(msg.ranges):
            if not msg.range_min <= d <= min(1.35, msg.range_max):
                continue
            angle = msg.angle_min + i * msg.angle_increment
            x, y = d * math.cos(angle), d * math.sin(angle)
            near.append((x, y))
            if d <= 0.44 and all(
                (u - a) * (y - b) >= (v - b) * (x - a)
                for (a, b), (u, v) in zip(self.polygon, self.polygon[1:] + self.polygon[:1])
            ):
                hits += 1
        self.scan_history.append((sampled, stamp, near))
        self.polygon_hit = hits >= self.max_points
        if self.polygon_hit and self.nav:
            self.nav.cancel(now)

    def scan_obstacles(self, now, current):
        # The lidar follows the gimbal. A current pose can rotate an old echo
        # into the wrong lane. Try the most recent scan with a matching TF.
        for sampled, stamp, near in reversed(self.scan_history):
            if now - sampled > 0.4:
                break
            if not near:
                return frozenset(), True
            origin, yaw = self.pose(stamp)
            if origin is None:
                continue
            c, s = math.cos(yaw), math.sin(yaw)
            echoes = [(origin[0] + c * x - s * y, origin[1] + s * x + c * y) for x, y in near]
            fix = self.engine.destination if self.engine.match.move == "ADJUST_ONCE" else None
            return obstacles(self.engine.arena, current, echoes, fix), True
        return frozenset(), False

    def pose(self, stamp=None):
        try:
            trans = self.tf.lookup_transform(
                "map", "base_link", stamp if stamp is not None else Time()
            ).transform
        except TransformException:
            return None, 0.0
        q = trans.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (trans.translation.x, trans.translation.y), yaw

    def sensor_fault(self, now):
        if not self.active or now - self.nav_stamp >= 0.2:
            return "/nav_active 未接管或已断流"
        if not self.healthy or now - self.health_stamp >= 0.3:
            return "/gicp_healthy 定位失效或已断流"
        if now - self.scan_stamp > 0.4:
            return "原始 /scan 未收到或已过期"
        if self.polygon_hit:
            return "原始 /scan 触发 PolygonStop"
        return ""

    def block_reason(self, now):
        if now - self.nav_stamp >= 0.2 or now - self.health_stamp >= 0.3:
            self.interrupt_goal(now)
        return self.sensor_fault(now) or (
            "目标已中断，等待 /sentry_decision/rearm" if self.interrupted else "")

    def update(self):
        now = time.monotonic()
        nav = self.nav
        feedback, self.feedback = self.feedback, None
        if nav:
            for event in nav.poll(now):
                feedback = event
                self.tag = None
        p, yaw = self.pose()
        reason = self.block_reason(now)
        if not reason and nav and not nav.ready():
            reason = nav.fault or "等待 Nav2 动作服务器"
        blocked, observed = self.scan_obstacles(now, p) if p and not reason else (frozenset(), False)
        r = self.ref.snapshot(now)
        epoch = (r.round_id, r.stage, r.robot_id, r.death_count, r.revival_count)
        if self.vision_epoch != epoch:
            self.vision = Vision()
            self.vision_epoch = epoch
        world = World(
            view=self.vision.read(self.get_clock().now().nanoseconds * 1e-9),
            position=p,
            localized=p is not None,
            navigation_ok=not reason,
            stopped=bool(reason),
            reason=reason,
            blocked=blocked,
            route_observed=observed,
            old_goal=bool(nav and nav.cancelling),
            feedback=feedback,
            remaining_m=nav.remaining if nav else None,
        )
        d = self.engine.step(now, r, world)
        choice = d.choice
        if nav:
            if nav.busy and (reason or not choice.target or self.tag != choice.tag):
                nav.cancel(now)
            elif choice.issued and not reason and not nav.busy:
                if nav.send(choice.tag, *d.point, yaw, now):
                    self.tag = choice.tag
                else:
                    self.feedback = NavResult(choice.tag, "FAILED", detail=nav.fault or "send failed")
        state = dict(
            mode="execute" if nav else "shadow",
            action=choice.action,
            objective=choice.objective,
            engagement=d.engagement,
            field=asdict(d.field),
            tactics=asdict(d.tactics),
            referee_source="serial" if self.fd is not None else "topic",
            samples=dict(
                clock=r.game_seq,
                health=r.status_seq,
                board=r.event_seq,
                cards=r.rfid_seq,
                points=r.score_seq,
                allies=r.allies_seq,
                shots=r.shot_seq,
            ),
            heat_17mm=r.heat_17mm,
            heat_limit=r.heat_limit,
            cooling_per_s=r.cooling_per_s,
            power=[r.gimbal_powered, r.chassis_powered, r.shooter_powered],
            buffs=dict(
                recovery=r.recovery_buff,
                cooling=r.cooling_buff,
                defence=r.defence_buff,
                vulnerability=r.vulnerability,
                attack=r.attack_buff,
            ),
            shot_reported=r.recent_shot,
            damage_diff=r.damage_diff,
            referee_xy=dict(self=r.self_xy, heavy=r.ally_heavy_xy, infantry=r.ally_infantry_xy),
            stage=r.stage,
            robot_id=r.robot_id,
            winner=r.winner,
            death_count=r.death_count,
            revival_count=r.revival_count,
            must_home=self.engine.match.must_home,
            life_unknown=self.engine.match.unknown,
            home_card=r.supply_card,
            red_card=r.red_card,
            yellow_count=r.yellow_count,
            last_warning=[r.warning_level, r.warning_robot_id, r.warning_count],
            damage_type=r.hurt_reason,
            supply_active=r.supply_active,
            gold=r.gold,
            blocked=sorted(blocked),
            route_observed=observed,
            point=d.point,
            tag=choice.tag,
            reason=d.reason,
            hp=r.hp,
            reserve=d.reserve_hp,
            remaining=r.remaining_s,
            cycle_s=round(d.cycle_s, 1),
            ammo=r.ammo,
            resource=choice.resource,
            buffer_j=r.buffer_j,
            pace=choice.pace,
            center_active=r.center_active,
            center_owner=r.center_owner,
            card=r.center_card,
            control=[r.ally_control, r.enemy_control],
            cover=self.engine.covered,
            ally_hp=[r.ally_heavy_hp, r.ally_infantry_hp],
            hills=[r.red_owner, r.blue_owner],
            hills_active=[r.red_active, r.blue_active],
        )
        self.status.publish(String(data=json.dumps(state, ensure_ascii=False)))
        key = choice.action, choice.objective, d.reason, d.point, d.tactics.objective, d.tactics.relay
        if key != self.prev:
            line = (
                f"被拦停: {d.reason}"
                if choice.action == "STOP_SAFE"
                else f"{choice.action} · {choice.objective} · {d.tactics.objective} HP={r.hp} {d.point or ''} {'' if d.reason == choice.action else d.reason}"
            )
            self.get_logger().info(line)
            self.prev = key


def run(arena, execute, fd, topic):
    rclpy.init(args=[])
    node = DecisionNode(arena, execute, fd, topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.timer.cancel()
        if rclpy.ok() and node.nav and node.nav.busy:
            node.nav.cancel(time.monotonic())
            end = time.monotonic() + 1.0
            while node.nav.busy and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                node.nav.poll(time.monotonic())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
