# RM2027 真机走廊 Nav2

本目录只负责真机走廊单点导航的 Nav2 配置、启动与统一入口，不包含感知、仿真和电机控制。

## 硬件与公共契约

- 四全向轮哨兵，footprint `0.60 x 0.64 m`（车体 0.56x0.60 + 四边 2cm）。
- Mid-360 倒装在云台上。
- 感知侧提供：
  - TF：`map -> odom -> base_link -> front_mid360`
  - 话题：`/odometry`、`/scan`、`/map`
- Nav2 输出：`/cmd_vel`（`velocity_smoother` 的 `cmd_vel_smoothed` remap）。
- 统一环境：`ROS_DOMAIN_ID=0`、`use_sim_time:=false`、根命名空间 `/`。
- `ROS_LOCALHOST_ONLY=1`：`auto_aim.service` 中的 `rm_serial_driver` 以该模式运行，
  导航必须与它一致，否则 `/cmd_vel` 无法送达。感知进程也必须使用同一设置；
  如感知明确使用默认 DDS，可用 `ROS_LOCALHOST_ONLY=0 ./run_real_nav.sh ...` 覆盖。

## 文件

```text
nav2/nav2_params_corridor_real.yaml   Nav2 参数（纯平移、保守限速、走廊 inflation）
nav2/nav2_corridor_bt.xml             无 Spin/BackUp 的行为树
nav2/real_nav2.launch.py              只启动 Nav2 服务
nav2/slam_real.yaml                   建图用 slam_toolbox 参数
nav2/maps/                            save-map 输出目录（运行时创建）
run_real_nav.sh                       统一入口
README.md                             本文件
```

`perception/`（Point-LIO + AMCL/建图）与 `tools/`（台架工具）属于其他轨道，
本脚本只调用、不修改：

```text
perception/real_mapping.launch.py       感知建图（Point-LIO + slam_toolbox）
perception/real_localization.launch.py  感知定位（Point-LIO + map_server + AMCL）
tools/bench_nav_test.py                 C 板 NAV 台架工具
```

## 环境叠加

`run_real_nav.sh` 按下面的顺序建立环境（与 `nav2027-native-20261201/run-native.sh`
的离线 Nav2 1.1.18 方案一致）：

1. `/opt/ros/humble/setup.bash`
2. `nav2027-native-20261201/workspace/install/local_setup.bash`
3. `AMENT_PREFIX_PATH = workspace/install : deps/opt/ros/humble : ...`
4. `LD_LIBRARY_PATH = workspace/install/lib : deps/opt/ros/humble/lib : deps/usr/lib : ...`
5. `PYTHONPATH = deps/python : deps/opt/ros/humble/... : ...`
6. `~/livox_ws/install/setup.bash`
7. `~/ros_ws/install/setup.bash`

不加载 Gazebo、不设置 `ROS_DOMAIN_ID=129`、不加载仿真的 Fast DDS profile。

## 命令

```bash
cd ~/nav2027_real

./run_real_nav.sh check
./run_real_nav.sh mapping sensor_z:=0.25 sensor_yaw:=0.0
./run_real_nav.sh save-map corridor
./run_real_nav.sh loc corridor sensor_z:=0.25 sensor_yaw:=0.0
./run_real_nav.sh nav corridor sensor_z:=0.25 sensor_yaw:=0.0
./run_real_nav.sh loc sensor_z:=0.25 sensor_yaw:=0.0   # 用 perception 默认地图
./run_real_nav.sh bench --axis vx --speed 0.1 --duration 3
```

- `check`：包解析、Nav2 可执行文件/插件库 `ldd`、YAML/XML/Python 语法、
  走廊关键参数断言、`ros2 launch --show-args` 评估。
- `mapping`：启动 `perception/real_mapping.launch.py`（Mid-360 + Point-LIO +
  slam_toolbox）。必须传实测 `sensor_z`、`sensor_yaw`；其他感知参数原样透传。
- `save-map`：调用 `nav2_map_server/map_saver_cli`，输出到
  `nav2/maps/<name>.{yaml,pgm}`。
- `loc` / `nav`：
  - 未检测到 `/scan` + `/odometry` 时，先启动 `perception/real_localization.launch.py`
    （Point-LIO + map_server + AMCL），等待 `/scan`、`/map` 后启动 Nav2；
  - 检测到感知已在运行（`/scan` + `/odometry`）时，只启动 Nav2，不重复启动
    lidar/Point-LIO/map_server；
  - `[map]` 传给 **perception 的 map_server**，不会由 Nav2 launch 再启动一个
    map_server；不传时使用 perception 的默认地图；
  - `nav` 只打印目标示例，不会自动发送目标。
- `bench`：调用 `tools/bench_nav_test.py`（若存在 `tools/bench.sh` 优先用它）。
- 单独调试 Nav2 时可直接用 `nav2/real_nav2.launch.py map:=<yaml>`；此时不要再启动
  perception 的 map_server，避免两个 `/map` 发布者。

## 无电机运行

本目录的脚本只启动感知与 Nav2，不启动仿真、不启动电机驱动、不主动发布非零
`/cmd_vel`。感知 launch 会启动 Livox 驱动和 Point-LIO，这是传感器链路，不是底盘电机。
真机运动还需要：

1. `rm_serial_driver` 或等价底盘驱动运行；
2. C 板 NAV 仲裁满足：SB 中位、SA 使能、主机 `ENABLE=1`；
3. 急停/遥控接管可用；
4. 第一次测试轮子离地或底盘架空。

## 窄走廊重点微调参数

| 参数 | 当前值 | 调整方向 |
| --- | --- | --- |
| `inflation_radius` | 0.45 m | 走廊更窄时降到 0.40~0.45；过大会让靠墙代价过高 |
| `cost_scaling_factor` | 3.0 | 越小越“贴墙”，越大越居中；窄走廊可试 2.5~3.0 |
| `v_linear_max` | 0.30 m/s | 首次实车可降到 0.15~0.20 |
| `max_accel/max_decel` | ±0.5 m/s² | 按实车制动距离重测 |
| `xy_goal_tolerance` | 0.08 m | 与定位重复性匹配，不建议小于定位 p95 |
| `lookahead_dist` | 0.5 m | 走廊窄/速度低时可降到 0.35~0.45 |
| `required_movement_radius` | 0.5 m / 30 s | 卡住检测；实车可缩短时间 |
| `allow_unknown` | false | 未知区域禁止规划；建图不完整时先补图 |
| `footprint_padding` | 0.0 | footprint 已含 2cm，不要重复加 |

## 排查

- `check` 报包缺失：确认先完成 `nav2027-native-20261201/workspace` 的构建，并且
  `deps/opt/ros/humble` 存在。
- `check` 报 `ldd not found`：检查 `LD_LIBRARY_PATH` 是否包含 workspace/overlay/deps。
- `/cmd_vel` 没有到 C 板：确认 `ROS_LOCALHOST_ONLY` 与 `auto_aim.service` 一致，
  并确认 `rm_serial_driver` 已订阅 `/cmd_vel`。
- costmap 一直空：确认 `/scan` 的 `frame_id` 能通过 TF 链变换到 `base_link`。
- 规划失败：确认 `/map` 已发布、`allow_unknown=false` 下目标在已知可通行区域。