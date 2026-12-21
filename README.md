# RoboMaster 2027 哨兵 · STM32 电控与 ROS 2 实车导航

这台 15.9 kg 的哨兵要在底盘持续旋转时沿规划路径行驶。倒装在云台上的 Livox Mid-360 提供点云，ROS 2 Humble 负责定位与路径跟踪，STM32F407 在 100 W 底盘功率上限下控制四个全向轮。

**从定位到车轮，重点看三处。**

- **在场地里找到起点。** [全局初始化](nav2027_real/tools/auto_init_pose_3d.py)先用二维墙体匹配筛选候选位姿，再用三维 KD-Tree 校验。在实扫场地图上，首次定位误差中位数约为 **5–6 cm**。
- **底盘旋转时保持平移方向。** [速度合成节点](nav2027_real/tools/spin_cmd_mixer.py)将 Nav2 的平移指令与自旋角速度合成，再交给速度平滑和防撞节点。[底盘固件](c-board/applications/robot/chassis/)把目标速度分配给四个车轮。
- **分开验证软件与实车。** [主机测试](c-board/tests/host/)用于核对控制逻辑，[场地地图](nav2027_real/maps3d/corridor_20261211_040302/)和[定位配置](nav2027_real/perception/)记录实车导航的输入条件。

[电控固件](c-board/) · [导航与建图](nav2027_real/) · [视觉工作区](vision_ws/src/) · [实车项目说明](https://czself.github.io/resume/#/projects/rm2027-sentinel)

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

### 3. `vision_ws/` · 相机、视觉与串口通信

[海康相机节点](vision_ws/src/ros2_hik_camera/)接入图像，[视觉模块](vision_ws/src/rm_auto_aim/)处理目标观测，[串口驱动](vision_ws/src/rm_serial_driver/)负责与电控板通信。

## 2027 机甲大师高校联盟赛资料

[底盘与导航通信](c-board/docs/navigation/chassis_nav_link.md) · [导航方案对照](c-board/docs/navigation/nav_stack_migration_comparison_20261207.md)

项目参考《RoboMaster 2027 机甲大师高校联盟赛参赛手册》和《比赛规则手册》V1.0.0（2026-10-15）。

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
