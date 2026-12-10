#!/usr/bin/env python3
"""Read-only operator view of planar coverage during 3D acquisition."""
from collections import deque
import json
import math
import os
from pathlib import Path
import time
import tkinter as tk

import numpy as np
from PIL import Image, ImageTk
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_ros import Buffer, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def neighbors(mask):
    out = np.zeros_like(mask)
    out[1:] |= mask[:-1]
    out[:-1] |= mask[1:]
    out[:, 1:] |= mask[:, :-1]
    out[:, :-1] |= mask[:, 1:]
    return out


class Coverage(Node):
    def __init__(self, session):
        super().__init__('mapping_coverage_view')
        self.session = Path(session)
        self.grid = self.info = None
        self.map_received = 0
        self.tf_buffer = Buffer()
        self.listener = TransformListener(self.tf_buffer, self)
        self.history = deque(maxlen=20000)
        self.odom_frame = 'odom'
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.odom_sub = self.create_subscription(Odometry, '/odometry', self.on_odom,
                                                QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.root = tk.Tk()
        self.root.title('扫图覆盖：看蓝灰色边界，沿走廊补扫')
        self.root.geometry('1280x800+0+0')
        self.root.configure(bg='#eef2f5')
        self.root.option_add('*Font', ('Noto Sans CJK SC', 11))
        title = tk.Frame(self.root, bg='#132b40', padx=18, pady=10)
        title.pack(fill='x')
        tk.Label(title, text='扫图覆盖', font=('Noto Sans CJK SC', 20, 'bold'),
                 fg='white', bg='#132b40').pack(side='left')
        tk.Label(title, text='俯视图  ·  三维数据持续录制', fg='#c2dbe9',
                 bg='#132b40').pack(side='left', padx=18)
        tk.Button(title, text='看全部', command=self.fit).pack(side='right', padx=4)
        tk.Button(title, text='放大 ＋', command=lambda: self.zoom(1.3)).pack(side='right', padx=4)
        tk.Button(title, text='缩小 －', command=lambda: self.zoom(1/1.3)).pack(side='right', padx=4)
        body = tk.Frame(self.root, bg='#eef2f5')
        body.pack(fill='both', expand=True, padx=12, pady=12)
        self.canvas = tk.Canvas(body, bg='#d4e3ed', highlightthickness=0)
        self.canvas.pack(side='left', fill='both', expand=True)
        side = tk.Frame(body, bg='white', width=266, padx=16, pady=16)
        side.pack(side='right', fill='y', padx=(12, 0))
        side.pack_propagate(False)
        tk.Label(side, text='怎么判断补扫位置', bg='white', fg='#152f43',
                 font=('Noto Sans CJK SC', 14, 'bold')).pack(anchor='w', pady=(0, 12))
        for color, label in [('#f6f5ef', '浅色：已观测空间'), ('#243b4b', '深色：墙壁 / 障碍'),
                             ('#b8d2e3', '蓝灰：尚未观测'), ('#f07832', '橙箭头：当前位置 / 云台朝向'),
                             ('#0b9c81', '绿线：此窗口开启后的轨迹'), ('#c3345d', '编号圈：可参考的补扫边界')]:
            row = tk.Frame(side, bg='white')
            row.pack(fill='x', pady=6)
            swatch = tk.Canvas(row, width=18, height=18, bg=color,
                               highlightthickness=1, highlightbackground='#cbd5dc')
            swatch.pack(side='left', padx=(0, 8))
            tk.Label(row, text=label, bg='white', anchor='w', wraplength=208,
                     justify='left').pack(side='left')
        self.tip = tk.Label(side, text='等地图更新…', bg='#edf6fa', fg='#16455c',
                            wraplength=228, justify='left', padx=10, pady=12)
        self.tip.pack(fill='x', pady=18)
        tk.Label(side, text='沿浅色可通行区域靠近编号边界，\n慢慢观察门口和转角，再原路返回。\n\n墙后面的蓝灰区不用为了消色去扫。\n编号不是自动驾驶目标。',
                 bg='white', fg='#435a6c', wraplength=230, justify='left').pack(anchor='w')
        tk.Label(side, text='这张图帮助判断平面覆盖。\n三维重影、漂移和点云质量，\n收图时另外检查。',
                 bg='white', fg='#647888', wraplength=230, justify='left').pack(anchor='w', pady=18)
        self.status = tk.Label(self.root, bg='#132b40', fg='white', anchor='w', padx=18, pady=8)
        self.status.pack(fill='x')
        self.auto_fit = True
        self.scale = 1.0
        self.offset = (0, 0)
        self.drag = None
        self.photo = None
        self.last_draw = 0
        self.frontier_key = None
        self.frontiers = []
        self.canvas.bind('<ButtonPress-1>', self.drag_start)
        self.canvas.bind('<B1-Motion>', self.drag_move)
        self.canvas.bind('<Button-4>', lambda e: self.zoom(1.2))
        self.canvas.bind('<Button-5>', lambda e: self.zoom(1/1.2))
        self.root.protocol('WM_DELETE_WINDOW', self.close)

    def on_map(self, msg):
        self.grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.info = msg.info
        self.map_frame = msg.header.frame_id
        self.map_received = time.monotonic()
        self.frontier_key = None

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_frame = msg.header.frame_id
        if not self.history or math.hypot(p.x-self.history[-1][0], p.y-self.history[-1][1]) > 0.04:
            self.history.append((p.x, p.y))

    def world_grid(self, x, y):
        origin = self.info.origin
        a = yaw(origin.orientation)
        dx, dy = x-origin.position.x, y-origin.position.y
        return ((math.cos(a)*dx + math.sin(a)*dy)/self.info.resolution,
                (-math.sin(a)*dx + math.cos(a)*dy)/self.info.resolution)

    def pixel(self, gx, gy):
        return self.offset[0]+gx*self.scale, self.offset[1]+(self.info.height-gy)*self.scale

    def fit(self):
        self.auto_fit = True
        self.last_draw = 0

    def zoom(self, factor):
        if self.info is None:
            return
        cx, cy = self.canvas.winfo_width()/2, self.canvas.winfo_height()/2
        self.offset = (cx+(self.offset[0]-cx)*factor, cy+(self.offset[1]-cy)*factor)
        self.scale = min(40, max(0.2, self.scale*factor))
        self.auto_fit = False
        self.last_draw = 0

    def drag_start(self, event):
        self.drag = (event.x, event.y, self.offset)

    def drag_move(self, event):
        x, y, old = self.drag
        self.offset = (old[0]+event.x-x, old[1]+event.y-y)
        self.auto_fit = False
        self.last_draw = 0

    def compute_frontiers(self, robot):
        key = (self.map_received, int(robot[0]), int(robot[1]))
        if key == self.frontier_key:
            return
        self.frontier_key = key
        free = (self.grid >= 0) & (self.grid < 25)
        blocked = self.grid >= 25
        radius = math.ceil(0.40/self.info.resolution)
        padded = np.pad(blocked, radius)
        unsafe = np.zeros_like(blocked)
        h, w = blocked.shape
        for dy in range(-radius, radius+1):
            for dx in range(-radius, radius+1):
                if dx*dx+dy*dy <= radius*radius:
                    unsafe |= padded[radius+dy:radius+dy+h, radius+dx:radius+dx+w]
        passable = free & ~unsafe
        rx, ry = int(robot[0]), int(robot[1])
        ys, xs = np.nonzero(passable)
        if not len(xs):
            self.frontiers = []
            return
        nearest = np.argmin((xs-rx)**2+(ys-ry)**2)
        if math.hypot(xs[nearest]-rx, ys[nearest]-ry)*self.info.resolution > 0.6:
            self.frontiers = []
            return
        reachable = np.zeros_like(free)
        queue = deque([(int(ys[nearest]), int(xs[nearest]))])
        reachable[queue[0]] = True
        while queue:
            y, x = queue.popleft()
            for ny, nx in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                if 0<=ny<h and 0<=nx<w and passable[ny,nx] and not reachable[ny,nx]:
                    reachable[ny,nx] = True
                    queue.append((ny,nx))
        candidates = reachable & neighbors(self.grid < 0)
        visited = np.zeros_like(candidates)
        groups = []
        for y, x in zip(*np.nonzero(candidates)):
            if visited[y,x]:
                continue
            queue = deque([(int(y),int(x))]);visited[y,x] = True;group = []
            while queue:
                cy,cx = queue.popleft();group.append((cx,cy))
                for dy in (-1,0,1):
                    for dx in (-1,0,1):
                        ny,nx=cy+dy,cx+dx
                        if 0<=ny<h and 0<=nx<w and candidates[ny,nx] and not visited[ny,nx]:
                            visited[ny,nx]=True;queue.append((ny,nx))
            if len(group)*self.info.resolution < 0.60:
                continue
            points=np.asarray(group)
            center=points.mean(axis=0)
            best=points[np.argmin(((points-center)**2).sum(axis=1))]
            distance=np.linalg.norm(best-np.asarray(robot))*self.info.resolution
            if distance > 2.0:
                groups.append((distance,best.tolist()))
        selected = []
        for _, point in sorted(groups,key=lambda item:item[0]):
            if all(np.linalg.norm(np.asarray(point)-previous)*self.info.resolution > 2.0
                   for previous in selected):
                selected.append(point)
            if len(selected) >= 5:
                break
        self.frontiers = selected

    def draw(self):
        if self.info is None:
            self.status.configure(text='正在接收地图…  采集独立运行，关闭此窗口不会停止录制。')
            return
        width,height=self.canvas.winfo_width(),self.canvas.winfo_height()
        if width < 10 or height < 10:
            return
        if self.auto_fit:
            self.scale=min((width-70)/self.info.width,(height-70)/self.info.height)
            self.offset=((width-self.info.width*self.scale)/2,
                         (height-self.info.height*self.scale)/2)
        rgb=np.full((*self.grid.shape,3),(184,210,227),dtype=np.uint8)
        rgb[(self.grid>=0)&(self.grid<25)]=(246,245,239)
        rgb[(self.grid>=25)&(self.grid<65)]=(128,147,157)
        rgb[self.grid>=65]=(36,59,75)
        image=Image.fromarray(np.flipud(rgb))
        image=image.resize((max(1,int(self.info.width*self.scale)),
                            max(1,int(self.info.height*self.scale))),getattr(Image,'Resampling',Image).NEAREST)
        self.photo=ImageTk.PhotoImage(image)
        self.canvas.delete('all')
        self.canvas.create_image(*self.offset,image=self.photo,anchor='nw')
        robot=None
        pose_age=None
        try:
            transform=self.tf_buffer.lookup_transform(self.map_frame,'base_link',rclpy.time.Time())
            p=transform.transform.translation
            robot=self.world_grid(p.x,p.y)
            heading=yaw(transform.transform.rotation)-yaw(self.info.origin.orientation)
            stamp=transform.header.stamp
            pose_age=time.time()-stamp.sec-stamp.nanosec*1e-9
        except Exception:
            heading=0
        try:
            transform=self.tf_buffer.lookup_transform(self.map_frame,self.odom_frame,rclpy.time.Time())
            a=yaw(transform.transform.rotation);p=transform.transform.translation
            cs,sn=math.cos(a),math.sin(a)
            trail=[]
            for x,y in self.history:
                trail.extend(self.pixel(*self.world_grid(p.x+cs*x-sn*y,p.y+sn*x+cs*y)))
            if len(trail)>=4:
                self.canvas.create_line(*trail,fill='#0b9c81',width=3)
        except Exception:
            pass
        if robot is not None and pose_age is not None and pose_age<2:
            self.compute_frontiers(robot)
            for number,point in enumerate(self.frontiers,1):
                x,y=self.pixel(*point)
                self.canvas.create_oval(x-15,y-15,x+15,y+15,fill='#fff0f5',outline='#c3345d',width=3)
                self.canvas.create_text(x,y,text=str(number),fill='#a51b43',font=('Noto Sans CJK SC',12,'bold'))
            x,y=self.pixel(*robot)
            radius=max(7,0.295/self.info.resolution*self.scale)
            self.canvas.create_oval(x-radius,y-radius,x+radius,y+radius,outline='#f07832',width=3)
            tip=(x+math.cos(heading)*26,y-math.sin(heading)*26)
            self.canvas.create_line(x,y,*tip,fill='#f07832',width=5,arrow=tk.LAST,arrowshape=(14,17,7))
            self.canvas.create_text(x,y+radius+16,text='你在这里',fill='#a64312',font=('Noto Sans CJK SC',12,'bold'))
        else:
            self.frontiers=[]
        pixels_per_m=self.scale/self.info.resolution
        self.canvas.create_line(24,height-28,24+pixels_per_m,height-28,fill='#233d4d',width=3)
        self.canvas.create_text(24+pixels_per_m/2,height-42,text='1 米',fill='#233d4d')
        self.canvas.create_text(18,18,text='拖动平移  ·  滚轮缩放',anchor='nw',fill='#395669')
        if robot is None or pose_age is None or pose_age>=2:
            self.tip.configure(text='当前位置暂时不可用。\n先保持静止，等定位更新。',bg='#fff0d6')
        elif self.frontiers:
            self.tip.configure(text=f'找到 {len(self.frontiers)} 处可参考边界。\n看编号附近的蓝灰区域，\n从可通行一侧慢慢补扫。',bg='#edf6fa')
        else:
            self.tip.configure(text='当前没有明显的可达补扫边界。\n可沿原路返回起点，\n并检查门口、转角是否漏扫。',bg='#edf6fa')
        now=time.time();capture=None
        try:
            capture=json.loads((self.session/'capture_status.json').read_text())
            age=now-capture['updated_unix']
            save_state='三维保存正常' if age<15 else f'三维保存已 {age:.0f} 秒未更新'
            count=f"累计 {capture['scans']} 帧"
        except Exception:
            save_state='等待三维保存状态';count=''
        age=time.monotonic()-self.map_received
        observed=((self.grid>=0)&(self.grid<25)).sum()*self.info.resolution**2
        pose_state='位置正常' if pose_age is not None and pose_age<2 else '位置未更新'
        self.status.configure(text=f'{save_state}   ·   {count}   ·   已观测平面 {observed:.1f} m²   ·   地图 {age:.0f} 秒前更新   ·   {pose_state}',
                              bg='#132b40' if capture and now-capture['updated_unix']<15 else '#8a3131')

    def tick(self):
        if not rclpy.ok():
            return
        for _ in range(20):
            rclpy.spin_once(self,timeout_sec=0)
        try:
            if time.monotonic()-self.last_draw>0.7:
                self.draw();self.last_draw=time.monotonic()
        finally:
            self.root.after(50,self.tick)

    def close(self):
        self.root.destroy()


def main():
    import sys
    rclpy.init()
    node=Coverage(sys.argv[1])
    node.tick()
    try:
        node.root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
