# RM2027 哨兵实机导航

[2027 联盟赛 3V3 哨兵决策](sentry_decision/README.md) · 在已有导航栈上运行 `./run_real_nav.sh decision`，默认只发布决策状态，不发送导航目标。

实机运行在小主机的 `~/nav2027_real`。当前场地采用 Point-LIO、三维先验点云定位与 Nav2 二维代价地图。详见[场地导航实测与复查方法](../c-board/docs/navigation/arena_nav_20261220.md)。

- `./run_real_nav.sh nav3d` 启动自动初定位，连续 5 次通过 GICP 门控且导航输入有效后才启动 Nav2。原始 `/scan` 供防撞和清空，`/scan_marking` 只标记障碍。启动命令不发目标。
- `./run_real_nav.sh diag3d` 启动隔离诊断，最终速度输出到 `/nav_diagnostic/cmd_vel`。`diagscan3d` 在隔离模式下使用双源障碍层。
- `./run_real_nav.sh trial3d` 启动低速隔离测试。平滑器对 x、y 各限幅 0.105 m/s，角速度为零。碰撞监控保留在限幅之后，最终速度只发往 `/nav_trial/cmd_vel`。本入口不转发到底盘，也不发送目标。测试前需核对实际话题连接和其他控制来源。
- `python3 tools/livox_temperature.py` 直接查询雷达核心温度和 HMS，支持驱动运行或退出时使用。
- 在接有 C 板 DAP 的操作电脑上，用 `python3 tools/temperature_monitor.py --status` 查看雷达与电机温度。
- 下文保留走廊测试及 AMCL 备选配置。场地参数以小主机当前部署和实测记录为准。

## 实车温度告警

在操作电脑的仓库 `nav2027_real/` 目录执行。已有服务运行时直接查状态即可。后台进程属于当前用户会话，重启电脑后需要再次启动。

```bash
systemd-run --user --collect --unit=rm2027-thermal --property=Type=exec \
  /usr/bin/python3 -u "$PWD/tools/temperature_monitor.py"
python3 tools/temperature_monitor.py --status
journalctl --user -u rm2027-thermal -f
```

每 2 秒采集一次。达到任一档位，本机桌面弹窗并播放提示音，持续超限每 60 秒再提醒。低于对应阈值 3°C 后解除该档。连续 7 秒无有效读数会报告中断。只提供告警，不发控制指令，也不改变导航或电机保护。默认值是现场提醒设置，不代表厂家温度上限。

| 部件 | 预警 | 高温 | 数据来源 |
| --- | ---: | ---: | --- |
| MID-360 系列核心 | 65°C | 75°C | SSH 调用车载 `~/nav2027_real/tools/livox_temperature.py --stream`。同时识别 [Livox HMS 温度告警](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/hms_code_mid360.rst) |
| 四个底盘轮、左右摩擦轮、云台偏航及俯仰 | 70°C | 85°C | 通过本机 CMSIS-DAP 只读 C 板实时 CAN 反馈，逐台检查在线状态 |
| M2006 拨弹电机 | — | — | [C610 说明书](https://rm-static.djicdn.com/tem/RM%20C610%E6%97%A0%E5%88%B7%E7%94%B5%E6%9C%BA%E8%B0%83%E9%80%9F%E5%99%A8%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%20%E5%8F%91%E5%B8%83%E7%89%88.pdf)中反馈帧 DATA[6] 为空。只显示 CAN 在线状态，测温需额外传感器 |

保持操作电脑登录，桌面通知和音频可用。小主机需可通过 SSH 免交互访问，默认 `myself@10.101.4.69`。电机采集需要本机 OpenOCD、gdb-multiarch、arm-none-eabi-objcopy 和与实机匹配的 `c-board/build-sentinel/output/app.elf`。GDB 仅解析本地 ELF。DAP 拔掉后电机读数不可用，雷达仍独立采集。

用 `systemctl --user stop rm2027-thermal` 停止监测，刷板或使用其他调试器前先释放探针。修改预警值时在启动命令末尾添加 `--lidar 65 75 --motor 70 85` 并替换相应数值。当前快照保存在 `$XDG_RUNTIME_DIR/rm2027-thermal.json`，过期时不应使用。

## 硬件与公共契约

- 四全向轮哨兵，footprint `0.60 x 0.64 m`（车体 0.56x0.60 + 四边 2cm）。
- Mid-360 倒装在云台上。
- 感知侧提供：
  - TF：`map -> odom -> base_link -> front_mid360`
  - 话题：`/odometry`、`/scan`、`/map`
- 正常导航时 `velocity_smoother` 输出 `cmd_vel_smoothed`，经 `collision_monitor` 后输出 `/cmd_vel`。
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

定位与导航启动入口不会自动发目标。小主机已有串口驱动，`nav3d` 的输出可到达底盘，`tools/nav_move.py` 与 `tools/sentry_hold_guard.py` 会发实车目标。隔离排查请使用上述诊断入口。
真机运动还需要：

1. `rm_serial_driver` 或等价底盘驱动运行；
2. C 板 NAV 仲裁满足：SB 中位、SA 使能、主机 `ENABLE=1`；
3. 急停/遥控接管可用；
4. 第一次测试轮子离地或底盘架空。

## 早期窄走廊调参记录（非当前场地配置）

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
