# RM2027 Sentry Full-Stack Repository (`rm2027-sentry`)

RoboMaster 2027 3V3 哨兵机器人全栈工程（4 轮 45° X 型全向轮底盘，整车 `15.9 kg`，云台倒装 Livox Mid-360 3D 激光雷达，底盘功率上限 `100 W`）。

## 仓库结构

本仓库自初始提交 `fc67eb6` 起直接管理 [`c-board/`](c-board/)。它与 `RM2027/RM2027/c-board/` 分属两个独立的 Git 仓库，两边的改动不会自动同步。

### 1. `c-board/` — STM32F407 嵌入式电控固件（FreeRTOS）
- 四全向轮底盘运动学逆解与小陀螺控制（支持导航指令在云台系下解耦并叠加底盘小陀螺）
- 双轴云台串级 PID、BMI088 IMU、视觉串口协议（`/cmd_vel` ↔ `rm_serial_driver`）与裁判系统数据解析
- Host 单元测试与标定/调参工具脚本

### 2. `nav2027_real/` — ROS 2 Humble 3D 定位与边转边导航栈
- **3D 感知与抗漂移重定位（`perception/` + `gicp_ws/src/` + `tools/auto_init_pose_3d.py`）**：
  - `Livox Mid-360 -> Point-LIO -> odom_base_bridge -> cloud_to_odom -> small_gicp_relocalization`
  - 启动全局自动初始化 `auto_init_pose_3d.py`（2D 墙体相关初筛 + 3D KD-Tree 校验，实测首锁中位误差 `~5–6 cm`）
  - 实时 `/scan` 切片高度 `0.12..1.20 m`（可靠检测 20 cm RMUL 2027 高地边缘），自滤半径 `0.38 m`
- **边转边导航 + 100 W 功率友好配置（`nav2/` + `tools/spin_cmd_mixer.py`）**：
  - 链路：`controller_server (pb_omni_pid_pursuit_controller)` → `spin_cmd_mixer` → `velocity_smoother` → `collision_monitor` → `/cmd_vel`
  - `spin_cmd_mixer.py` 支持：
    - 行进小陀螺 `/nav_spin_wz`（推荐 `3.4 rad/s`）+ **`0.08 s` 相位超前解耦补偿**（消除旋转平移画弧/末段螺旋）
    - 到点驻守自动切换**高速原地小陀螺** `/nav_idle_spin_wz`（推荐 `5.5 rad/s`，仅在 `/nav_active==True && /gicp_healthy==True` 时生效）
  - 四层防撞与阻尼：`robot_radius=0.40 m`、`inflation_radius=0.78 m`、`PolygonStop=0.43 m`、`PolygonSlowdown=0.58 m`、`approach_velocity_scaling_dist=1.25 m`
- **场地地图与可视化（`maps3d/corridor_20261211_040302/` + `rviz/arena_nav_3d.rviz`）**：
  - 实扫去噪 3D 先验点云 `map_3d_clean.pcd`（回环 Z 抖动 `3.1 cm`）
  - 严格对齐 RMUL 2027 启动区 + 实心红方高地 + `3.00 m` 中央战斗区的 2D 静态导航图 `map_2d_from_3d.pgm/.yaml`

## 2027 机甲大师高校联盟赛资料

- [参赛手册（V1.0.0，2026-10-15）](c-board/docs/规则/RoboMaster%202027%20机甲大师高校联盟赛参赛手册V1.0.0（20261015）.pdf)
- [比赛规则手册（V1.0.0，2026-10-15）](c-board/docs/规则/RoboMaster%202027%20机甲大师高校联盟赛比赛规则手册%20V1.0.0（20261015）.pdf)

## 快速使用

### 编译 C-Board 固件
```bash
cd c-board
./scripts/build.sh
```

### 上位机启动 3D 定位与 Nav2 导航
```bash
cd nav2027_real
./run_real_nav.sh loc3d
python3 tools/auto_init_pose_3d.py
python3 tools/wait_for_gicp.py
```

### 动态开启边转边导航与驻守高速小陀螺
```bash
# 行进间小陀螺（3.4 rad/s）
ros2 topic pub --once /nav_spin_wz std_msgs/msg/Float32 "{data: 3.4}"
# 到点后原地高速驻守小陀螺（5.5 rad/s）
ros2 topic pub --once /nav_idle_spin_wz std_msgs/msg/Float32 "{data: 5.5}"
```
