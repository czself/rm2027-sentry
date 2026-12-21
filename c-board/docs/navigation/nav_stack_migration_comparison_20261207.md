# RM2027 导航技术路线与三套框架对比

> 2026 年 12 月 20 日更新。场地图、冷启动定位、隔离规划和通信验收见[哨兵场地导航实测](arena_nav_20261220.md)与[C 板启动记录](cboard_startup_20261220.md)。下文保留 12 月 7 日对比时的参数和状态。

日期：2026-12-07  
范围：北极熊参考框架、`10.101.4.69` 远端小主机、RM2027 C 板与当前导航仿真/真机代码。  
结论状态：**方案已选型，尚未完成实车导航验收。**

## 1. 先给结论

结合现有 Mid-360、IMU、四全向轮底盘、C 板 0xA6 协议和已经存在的代码，推荐采用下面的组合：

```text
北极熊的感知/控制算法链
        +
远端小主机已经实现的真机 3D 定位骨架
        +
RM2027 自己的 TF、地图、参数和 C 板安全仲裁
```

运行时的主链路应为：

```text
Livox Mid-360 + IMU
  -> Point-LIO（高频局部里程计和去畸变点云）
  -> odom_base_bridge（3D 传感器位姿投影到平面底盘）
  -> cloud_to_odom（将当前点云放入 odom）
  -> small_gicp_relocalization（发布唯一的 map -> odom）
  -> 2D map_server / Nav2 costmap（由 3D 地图投影出的平面地图）
  -> Nav2 全向控制器
  -> velocity_smoother
  -> collision_monitor
  -> /cmd_vel
  -> rm_serial_driver（0xA6，50 Hz）
  -> C 板导航仲裁
  -> 麦轮底盘
```

这里的“3D 导航”应理解为：定位和障碍感知使用三维点云，地面机器人当前仍在 `x/y/yaw` 平面内规划和跟踪。比赛场地没有必须跨越的连续坡面或台阶时，不需要把 Nav2 全部改成三维规划器。把三维点云直接投影成可靠的平面障碍层，反而更容易验收和回滚。

AMCL 保留为两种用途：

1. 作为 2D 基线，用来判断“地图/扫描/控制器”是否正常；
2. 作为 GICP 失效时的应急定位路线。

AMCL 和 GICP 不能同时发布 `map -> odom`。任何时刻只能有一个全局定位源。

## 2. 本次检查到的代码和运行现场

### 本机 C 板仓库

路径：`/home/sz/coderepo/RM2027/RM2027/c-board`

当前工作树有大量未提交修改，导航相关文件是新增或修改状态。不能用 `git reset`、`git clean` 或覆盖式同步来整理仓库。导航接口已经具备：

- `0xA6` 导航帧：`vx/vy/wz`，小端，CRC-16/MCRF4XX，整帧 20 字节；
- C 板以 100 ms 判断导航帧新鲜度；
- SB 必须处于 `ROBOT_CONTROL_AUTO_ALIGN`，SA 必须使能；
- 摇杆接管、串口超时、急停等条件失效时立即退出并锁存；
- 退出锁存后必须将 SB 拨离中位再回中位，才允许重新接管；
- 遥测 `0x5A` flags bit5 反馈 `NAV_ACTIVE`；
- 主机侧 `/cmd_vel` 与视觉目标帧共用一个串口，发送侧使用同一把互斥锁。

参考文件：

- `applications/robot/command/nav_command_core.c/.h`
- `components/devices/vision/vision_protocol.c/.h`
- `components/devices/vision/vision_link.c/.h`
- `host/rm_serial_driver_nav/nav_packet.hpp`
- `docs/navigation/chassis_nav_link.md`

这部分已经完成主机单测、C 板编译、pty 冒烟和轮子离地台架测试，但“真实地面低速导航”仍未验收。

### 远端小主机 `10.101.4.69`

主机：`yzcontrol-1`，用户目录：`/home/myself`。

主要目录：

| 目录 | 实际内容 |
| --- | --- |
| `~/nav2027-native-20261201` | 原生 Gazebo/Nav2 仿真、北极熊参考包、地图和验证工具 |
| `~/nav2027_real` | 真机走廊导航、2D AMCL、3D GICP、地图处理工具 |
| `~/livox_ws` | Livox 驱动和 Point-LIO 工作空间 |
| `~/ros_ws` | 自动跟随、`rm_serial_driver` 和视觉相关 ROS 包 |

2026-12-07 检查到的运行状态：

- `auto_align.service` 正在运行；
- `rm_serial_driver` 正在运行；
- 当前没有发现 Point-LIO、small_gicp、Nav2 或 collision_monitor 进程；
- ROS 现场存在 `/cmd_vel` 和 `/nav_active` 话题；
- 运行中的串口驱动参数为 `nav_enable=true`、`nav_rate_hz=50.0`、`nav_cmd_timeout=0.25`；
- `/dev/ttyUSB0` 由自动跟随服务中的 `rm_serial_driver` 占用，不能再启动第二个串口驱动实例。

因此，远端代码已经准备好导航链路，但当前开机状态不是“导航已启动”，而是“视觉和串口服务已启动，等待导航栈接入”。

## 3. 北极熊参考框架、远端 native 仿真、远端真机的差异

| 项目 | 北极熊参考链 | `nav2027-native-20261201` 当前仿真 | `nav2027_real` 真机链 | 对 RM2027 的意义 |
| --- | --- | --- | --- | --- |
| 时间 | 仿真入口使用仿真时钟 | 原生入口使用 `use_sim_time=true` | 真机全部使用 `use_sim_time=false` | 仿真和真机不能共用一套时间参数 |
| ROS 隔离 | 按入口配置 | `run-native.sh` 使用 domain 129；容器入口文档还保留 domain 28 | domain 0，`ROS_LOCALHOST_ONLY=1` 与自动跟随服务一致 | 启动时必须明确入口，不能混用 domain |
| 传感器前端 | Point-LIO、loam_interface、扫描生成、地形分析 | Gazebo 点云/IMU 插件 + Point-LIO 参考链 | Livox Mid-360 + Point-LIO + C++ 去畸变点云 | 真机应优先复用远端 `cloud_registered_body` |
| 全局定位 | 参考链保留 GICP/先验地图路线 | 旧仿真入口的主流程以二维扫描/AMCL 为主；GICP 作为源码和备选链 | 3D 入口由 small_gicp 发布 `map -> odom`；2D 入口由 AMCL 发布 | 3D 和 AMCL 必须互斥 |
| 地图 | 点云先验、二维地图、地形地图 | Gazebo 场地和先验地图 | 3D PCD 清理后射线投影出 2D costmap 地图 | 3D 地图不等于 Nav2 直接使用三维规划 |
| 局部障碍 | 地形分析 + `IntensityVoxelLayer` | 当前 native 仿真配置显式启用 `IntensityVoxelLayer`，同时有 `obstacle_scan` | 真机走廊配置目前只启用 LaserScan `ObstacleLayer` | 真机当前是“3D 定位 + 2D 障碍层”，不是完整 3D 障碍规划 |
| 规划器 | 北极熊参考版本有自定义规划插件选项 | 当前可执行参数使用 `nav2_navfn_planner/NavfnPlanner` | 使用 `NavfnPlanner` | 先保持 Navfn，避免同时改规划器和定位器 |
| 控制器 | 全向 PID 路径跟踪器 | `pb_omni_pid_pursuit_controller`，仿真平移上限约 0.30 m/s | 同一控制器，真机配置上限约 1.00 m/s | 真机第一次测试必须手动降速 |
| 旋转 | 可选云台参考系/云台补偿 | 有 `gimbal_yaw`/fake frame 相关逻辑 | 走廊真机关闭控制器旋转，`wz=0` | 先把底盘平移控制和云台 Yaw 解耦 |
| 碰撞保护 | 由 costmap、地形层和入口脚本共同承担 | 当前入口未把 native 仿真结果当作真实 collision_monitor 验收 | 明确启动 `collision_monitor`，`/cmd_vel` 由其最终输出 | collision_monitor 必须单独做真机验收 |
| 底盘模型 | 依赖仿真插件和速度桥 | 速度伺服/运动学近似，不能代表轮地摩擦 | 通过串口 0xA6 到真实 C 板和麦轮 | 仿真只能验证软件连接，不能证明真实停车误差 |

### 远端 native 仿真的关键事实

`~/nav2027-native-20261201/2027_nav/config/nav2_params_multi_2027.yaml` 当前包括：

- `pb_omni_pid_pursuit_controller::OmniPidPursuitController`；
- `v_linear_min/max=-0.3/+0.3`；
- `max_velocity=[0.35, 0.35, 0.8]`；
- `pointcloud_to_laserscan` 生成 `obstacle_scan`；
- `pb_nav2_costmap_2d::IntensityVoxelLayer` 同时接收 `terrain_map_nav` 和 `terrain_map_ext_nav`；
- `NavfnPlanner`；
- 仿真时钟和 namespace 话题。

这套仿真比一个只使用 PGM 地图和圆形足迹的简化仿真更接近北极熊的算法链，但它仍然使用 Gazebo 插件提供的理想化运动与传感器数据，不能验证 Mid-360 外参、IMU 时间偏移、真实轮胎打滑或 C 板仲裁。

### 远端真机 3D 入口的关键事实

文件：`~/nav2027_real/perception/real_localization_3d.launch.py`。

真实链路为：

```text
/livox/lidar + /livox/imu
  -> pointlio_mapping
  -> /aft_mapped_to_init + /cloud_registered_body
  -> odom_base_bridge
  -> /odometry + TF odom -> base_link
  -> cloud_to_odom
  -> /cloud_registered_odom
  -> small_gicp_relocalization
  -> TF map -> odom
```

同时，`/cloud_registered_body` 经 `pointcloud_to_laserscan` 生成 `/scan`，供 Nav2 costmap 使用；`map_2d_from_3d.yaml` 只给 `map_server` 提供平面规划图。

该入口有以下保护参数：

- GICP 每 250 ms 更新一次；
- 点云全局/当前帧体素约 0.25 m；
- 最少内点数 80、最少内点比例 0.25；
- 平均误差、平移跳变、旋转跳变、Z 轴和 roll/pitch 都有门限；
- `quality_allow_bounded_recovery=false`。

这说明它适合做“连续跟踪和小范围全局修正”，不是把机器人从任意位置瞬间匹配到地图上的全局定位器。GICP 的初始 `map -> odom`、地图坐标原点和当前起点必须先对齐；否则质量门会拒绝跳变，位置可能一直停在错误的门口附近。

## 4. 为什么现在会出现“当前位置在门口”

当前现象不能直接归因于“3D 算法不行”，优先排查顺序应是：

1. **地图坐标原点和实际开机位置没有对应关系。** AMCL 配置默认初始位姿为 `(0,0,0)`；3D GICP 也需要足够接近的连续初值。机器人实际在门口时，如果地图原点在别处，Nav2 会把一个错误的全局位姿当成真值。
2. **倒装 Mid-360 的静态 TF 参数未按实物复测。** 远端默认 `sensor_roll=pi`、`sensor_z=0.53`、`sensor_yaw=-1.5019`。其中高度、云台前向偏角和实际倒装方向只要有一项不对，点云会发生系统性平移或旋转。
3. **地图与实时点云的高度带不一致。** 3D 入口默认 `scan_min_height=0.18`、`scan_max_height=1.2`。墙面、护栏或低矮障碍不在这个带内时，GICP 和 `/scan` 都会缺少约束。
4. **点云在错误坐标系中重复转换或漏转换。** `map -> odom -> base_link -> body` 必须只有一条清晰链路。Point-LIO 的工厂雷达-IMU 外参不能再叠加一遍倒装旋转；倒装关系应放在 `base_link -> front_mid360` 静态 TF。
5. **地图质量仍然有限。** 远端最新 2026-12-07 地图会话 `corridor_20261207_133622` 的清理统计为：原始点 582091、清理后 294013、动态点移除 93808、地面重复扫描高度中位扩散约 0.120 m。它能作为候选地图，但不能仅凭文件存在就认为已达到厘米级定位质量。
6. **GICP 是局部配准。** 当前代码设置最大对应距离、平移/旋转跳变和非平面修正门限，初始误差过大时会保持上一组有效修正或拒绝更新。需要显式的起点对齐和健康度监控。

因此，先用 AMCL 2D 基线验证地图、`/scan`、TF 和 Nav2 控制，再切回 3D GICP，是最快的定位问题分层方法；这不改变最终以 3D GICP 为主的选型。

## 5. 推荐的最终架构

### 5.1 定位层

主线：

```text
Point-LIO -> odom_base_bridge -> odom -> base_link
Point-LIO cloud -> cloud_to_odom -> small_gicp -> map -> odom
```

约束：

- Point-LIO 只发布高频局部运动和点云；
- `odom_base_bridge` 是 `odom -> base_link` 的唯一发布者；
- small_gicp 是 3D 模式下 `map -> odom` 的唯一发布者；
- `rm_serial_driver` 默认关闭云台到 `odom` 的导航 TF；
- 任何 AMCL 启动都必须停止 GICP，反之亦然。

### 5.2 障碍层

分两阶段：

1. **第一阶段：** `/cloud_registered_body -> /scan -> ObstacleLayer + InflationLayer + collision_monitor`。先保证实时性、可视化和停车行为可测量。
2. **第二阶段：** 真机点云稳定后，再把北极熊的 `IntensityVoxelLayer` 或等价三维体素层移植到真机，接入高度、强度和动态障碍过滤。不要在定位还未稳定时同时引入三维 costmap、旋转补偿和新规划器。

### 5.3 控制与底盘

上位机只输出 ROS 标准 `geometry_msgs/Twist`：

- `linear.x`：`base_link` 前进；
- `linear.y`：`base_link` 左移；
- `angular.z`：逆时针旋转。

串口驱动统一通过 50 Hz `0xA6` 发送，超时后速度置零；C 板继续负责最后一级安全仲裁。导航控制器、串口驱动和 C 板不能各自定义一套坐标变换。

### 5.4 行为树和碰撞保护

真机走廊使用当前远端的简化行为树：

- 5 Hz 检查目标更新和路径有效性；
- 路径失效时重规划；
- 恢复动作只清 costmap 和等待；
- 不在恢复阶段自动 `Spin`、`BackUp` 或输出旋转速度。

最终速度链必须保持：

```text
controller_server -> velocity_smoother -> cmd_vel_smoothed
                  -> collision_monitor -> /cmd_vel
```

`/cmd_vel` 只能有一个最终运动出口，避免 Nav2、测试脚本、遥控桥同时争抢底盘。

## 6. 方案选型矩阵

| 方案 | 定位能力 | 与当前硬件匹配 | 排障难度 | 对三维需求 | 当前建议 |
| --- | --- | --- | --- | --- | --- |
| 纯 AMCL + 2D 激光 | 取决于 2D 地图和扫描，容易建立基线 | 高 | 低 | 低 | 作为基线/回退 |
| 纯 Point-LIO 里程计 | 局部连续，长期会漂移 | 高 | 中 | 中 | 不能作为全局定位 |
| Point-LIO + GICP + 2D Nav2 | 局部高频 + 全局点云修正 | 高 | 中高 | 高 | **最终主方案** |
| 3D 点云直接三维规划 | 理论能力强 | 当前场地需求不足 | 高 | 最高 | 暂不作为第一阶段 |
| 只移植北极熊仿真 | 仿真链完整，真机适配不足 | 中 | 高 | 中高 | 只移植算法，不整包替换 |

选择“Point-LIO + GICP + 2D Nav2”是因为它同时满足三点：利用 Mid-360 的三维几何、保留 Nav2 平面规划成熟度、能接入现有 C 板速度和急停链路。AMCL 作为基线可以快速证明问题属于定位还是控制，但不应该覆盖最终的 3D 定位主线。

## 7. 分阶段迁移与验收

### 阶段 A：只读和基线

验收内容：

- `ros2 topic list`、`ros2 node list`、TF 树和参数来源可记录；
- 只有一个 `map -> odom` 发布者；
- `/odometry`、`/scan` 的时间戳单调且频率稳定；
- `/scan` 能在 RViz 中正确落到 `base_link`；
- 不启动 Nav2 时不会产生非零 `/cmd_vel`。

### 阶段 B：AMCL 2D 基线

只启动 `real_localization.launch.py` 和真机 Nav2，不启动 GICP。使用固定起点，记录：

- 起点 `map -> base_link` 误差；
- 直线 1 m、横移 1 m、原地转向的终点误差；
- `/scan` 到地图的可视重合度；
- Nav2 规划是否经过正确的门口/走廊区域。

这一阶段只回答“2D 地图、扫描、TF、控制器是否自洽”，不代表最终 3D 方案通过。

### 阶段 C：3D GICP 静态对齐

启动 `real_localization_3d.launch.py`，但先不发送导航目标。人工把机器人放在地图中已知的起点，验证：

- `map -> odom -> base_link` 方向和位置；
- `/gicp_healthy` 是否持续为真；
- GICP 修正是否连续，没有超过质量门限的跳变；
- 机器人静止时 `map -> base_link` 的 60 秒漂移；
- `relocalize_corridor.py` 的 2D 初始位姿工具只作为对照，不把 `/initialpose` 当作 GICP 的三维初始化接口。

建议验收门限：静止位置 p95 不超过 5 cm，航向 p95 不超过 3°；若达不到，先修地图、外参、时间同步和初始位姿，不要提高控制器增益。

### 阶段 D：底盘链路

轮子离地，保持 C 板安全条件：

- `vx=0.1`、`vy=0.1`、`wz=0.2` 逐项测试；
- 检查四轮方向和反馈符号；
- 暂停 `/cmd_vel` 发送后 100 ms 内退出 NAV 并停车；
- 推摇杆后立即退出 NAV；
- SB 拨离中位再回中位后才能重新接管；
- `NAV_ACTIVE` 和实际 C 板接管状态一致。

### 阶段 E：低速实车

第一轮落地速度建议：`|vx|, |vy| <= 0.15~0.20 m/s`，`|wz| <= 0.2 rad/s`。将远端真机配置中的 1.00 m/s 上限暂时降到低速，完成以下测试后再逐步放大：

- 直行 1 m；
- 横移 1 m；
- 走廊内单点导航；
- 人工放置静态障碍物，检查 collision_monitor 停车/减速；
- 断开或暂停串口，检查 C 板停车；
- 连续 10 次往返，记录 p50/p95 终点误差和失败原因。

### 阶段 F：恢复与长期运行

- GICP 暂时失效时，必须停止或降级导航，不得继续使用过期全局修正；
- `/cmd_vel` 超时必须输出零速度；
- Nav2、感知、串口任一进程退出都要有明确的停车策略；
- 记录 CPU、内存、点云频率、GICP 更新周期、串口丢帧和 C 板导航超时计数。

## 8. 当前问题清单和优先级

### P0：必须先解决

1. 实测并固定 `sensor_roll/pitch/yaw/x/y/z`，特别是倒装方向、离地高度和云台前向偏角。
2. 确认 3D 地图原点、机器人开机位置和 GICP 初始姿态的关系。
3. 用 RViz/TF 证明只有一个 `map -> odom` 发布者。
4. 在不发送运动命令的情况下确认 `/cloud_registered_body`、`/cloud_registered_odom` 和 `/scan` 的 frame_id、时间戳和频率。
5. 保持 `auto_align.service` 只启动一个 `rm_serial_driver`；导航栈接入时复用该节点，不要另开串口。

### P1：基线通过后处理

1. 将真机控制器和 `velocity_smoother` 限速调整为首轮低速值。
2. 为 3D GICP 增加清晰的健康度门禁和失效停车行为。
3. 把真机当前 LaserScan 障碍层与北极熊体素层逐步对照，不要一次性替换。
4. 统一仿真入口的 ROS domain、话题命名和 `use_sim_time`，避免 native 外层与容器入口混用。
5. 为地图生成保留原始 PCD、清理 PCD、2D 投影图和参数快照，便于回滚。

### P2：稳定后优化

1. 调整 GICP 体素分辨率、内点门限和更新周期；
2. 加入动态障碍滤除和更稳定的高度带；
3. 评估是否需要 `IntensityVoxelLayer`；
4. 再考虑北极熊的更高速度、云台协同和连续巡逻策略。

## 9. 禁止事项

- 不要同时启动 AMCL 和 small_gicp，让两个节点同时发布 `map -> odom`。
- 不要把倒装 `roll=pi` 同时写入静态 TF 和 Point-LIO 的工厂 `extrinsic_R`。
- 不要在定位误差未确认前靠增大 PID 增益“修正”位置问题。
- 不要把 Gazebo 的成功停车误差当作真实底盘精度。
- 不要在 `auto_align.service` 已占用 `/dev/ttyUSB0` 时再启动第二个 `rm_serial_driver`。
- 不要直接把北极熊整套启动脚本覆盖到 RM2027；应保留 RM2027 的串口协议、C 板仲裁、坐标约定和急停链路。
- 不要在确认安全条件前向实车发送非零 `/cmd_vel`。

## 10. 相关路径

### 远端真机

- `10.101.4.69:/home/myself/nav2027_real/README.md`
- `10.101.4.69:/home/myself/nav2027_real/perception/real_localization_3d.launch.py`
- `10.101.4.69:/home/myself/nav2027_real/perception/real_localization.launch.py`
- `10.101.4.69:/home/myself/nav2027_real/perception/odom_base_bridge.py`
- `10.101.4.69:/home/myself/nav2027_real/perception/cloud_to_odom.py`
- `10.101.4.69:/home/myself/nav2027_real/nav2/nav2_params_corridor_real.yaml`
- `10.101.4.69:/home/myself/nav2027_real/nav2/real_nav2.launch.py`
- `10.101.4.69:/home/myself/nav2027_real/tools/relocalize_corridor.py`
- `10.101.4.69:/home/myself/nav2027_real/tools/prepare_3d_map.py`

### 远端 native 仿真和北极熊参考包

- `10.101.4.69:/home/myself/nav2027-native-20261201/README-native.md`
- `10.101.4.69:/home/myself/nav2027-native-20261201/2027_nav/README.md`
- `10.101.4.69:/home/myself/nav2027-native-20261201/2027_nav/config/nav2_params_multi_2027.yaml`
- `10.101.4.69:/home/myself/nav2027-native-20261201/2027_nav/launch/nav2027_gz11.launch.py`
- `10.101.4.69:/home/myself/nav2027-native-20261201/2027_nav/pb_official/`

### RM2027 C 板和串口协议

- `/home/sz/coderepo/RM2027/RM2027/c-board/docs/navigation/chassis_nav_link.md`
- `/home/sz/coderepo/RM2027/RM2027/c-board/components/devices/vision/vision_protocol.h`
- `/home/sz/coderepo/RM2027/RM2027/c-board/applications/robot/command/nav_command_core.c`
- `/home/sz/coderepo/RM2027/RM2027/c-board/host/rm_serial_driver_nav/nav_packet.hpp`

## 11. 最终选型

当前项目不应在“AMCL 还是 3D”之间二选一。工程上应分层：

- **最终主线：** Point-LIO + small_gicp + 3D 点云生成 `/scan` + 2D Nav2 + collision_monitor + 0xA6 C 板协议；
- **短期基线：** Point-LIO + AMCL + 2D Nav2，用于快速确认地图、扫描、TF 和底盘控制；
- **仿真定位：** 使用远端 native 仿真验证节点连接、话题、参数、行为树和避障逻辑；
- **真机验收：** 以 10.101.4.69 的 `nav2027_real` 为骨架，先低速、先静态、先轮子离地，再逐步恢复速度和动态障碍测试。

这个方案保留了北极熊框架中真正有价值的算法和插件，同时不牺牲 RM2027 自己的底盘协议、安全开关、串口复用和急停逻辑。当前最优先的工作不是继续调 Nav2 速度，而是把真实起点、地图原点、倒装外参和 `map -> odom` 的唯一发布关系固定下来。
