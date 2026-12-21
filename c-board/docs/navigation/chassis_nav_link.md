# 底盘导航命令链路（0xA6）

> 2026 年 12 月 20 日更新。哨兵实机的雷达随云台转，当前哨兵配置由 C 板按云台相对角换算到底盘坐标。双向串口已恢复，见[C 板启动与通信实测](cboard_startup_20261220.md)。下文记录早期方案。

日期：2026-12-02
状态：**C 板侧已实现并通过主机测试与固件构建；上位机 `rm_serial_driver` 已改造、
`colcon build` 通过，并用 pty 冒烟测试验证 50 Hz/ENABLE/速度字段。实板台架待验收。**

## 1. 目标

实车导航时，机载计算机上的 Nav2/PB 控制器输出 `/cmd_vel`，需要通过视觉
串口把底盘速度下发给 C 板。原有 `0xA5/0x5A` 协议只承载云台目标与姿态，
没有底盘速度字段；`Input_Data_t` 也只接受遥控摇杆意图。本链路新增：

- 上位机 → C 板：`0xA6` 导航帧（vx/vy/wz）；
- C 板 → 上位机：遥测 flags bit5 `NAV_ACTIVE`，表示 C 板已接受接管；
- C 板仲裁：只有 SB 中位（AUTO_ALIGN）+ SA 使能 + 新鲜 `ENABLE=1` +
  摇杆未接管时才真正输出；退出后锁存，需把 SB 拨离中位再回中位。

## 2. 帧格式

`0xA6`，`len=16`，整帧 20 字节，CRC-16/MCRF4XX，小端。

| 偏移 | 类型 | 字段 | 说明 |
| ---: | --- | --- | --- |
| 0 | u8 | header | `0xA6` |
| 1 | u8 | len | `16` |
| 2 | u16 | flags | bit0 `ENABLE` |
| 4 | u16 | seq | 帧序号 |
| 6 | f32 | vx | 前进，m/s，ROS `base_link` +X |
| 10 | f32 | vy | 左移，m/s，ROS `base_link` +Y |
| 14 | f32 | wz | 逆时针，rad/s |
| 18 | u16 | crc16 | 小端 |

测试向量（flags=1, seq=0x1234, vx=0.5, vy=-0.25, wz=0.1）：

```text
A6 10 01 00 34 12 00 00 00 3F 00 00 80 BE CD CC CC 3D 60 DB
```

## 3. C 板侧实现（已完成）

| 文件 | 内容 |
| --- | --- |
| `components/devices/vision/vision_protocol.[ch]` | 0xA6 编解码、`RmVisionRx_PushFrames()` 混合流解析、有限值检查 |
| `components/devices/vision/vision_link.[ch]` | 导航帧新鲜度缓存（100 ms）、`NAV_ACTIVE` 遥测位、统计 |
| `applications/robot/command/nav_command_core.[ch]` | 纯逻辑仲裁状态机（可主机测试） |
| `applications/robot/command/nav_command.[ch]` | 从视觉链路读取 0xA6 并写入 `Input_Data_t` |
| `applications/robot/chassis/chassis.c` | NAV 分支：直接使用 m/s/rad/s，绕过云台系旋转/跟随/小陀螺，保留限幅/滤波/功率缩放 |
| `applications/robot/robot_app.c` | 在 `Input_GetData()` 之后、`Gimbal/Chassis_Update()` 之前调用 `NavCommand_Apply()` |

仲裁入口条件：

1. `input.control_mode == ROBOT_CONTROL_AUTO_ALIGN`（ET08 SB 中位）；
2. `operator_enable_request`（SA 上位）；
3. 遥控在线、数据有效、无急停；
4. 左摇杆 X/Y 与旋转意图都在 `ROBOT_NAV_STICK_OVERRIDE` 以内；
5. `RmVisionLink_GetNav()` 返回新鲜帧，且 `flags & ENABLE`；
6. 条件连续保持 `ROBOT_NAV_ENGAGE_STABLE_MS`（80 ms）后接管。

退出：任一条件失效立即退出并锁存；只有 `control_mode != AUTO_ALIGN`（操作者
把 SB 拨离中位）才清除锁存。这样链路恢复或操作者松手都不会让自主运动
突然恢复。

## 4. 上位机 `rm_serial_driver` 改造（待部署）

小主机上的 `~/ros_ws/src/rm_serial_driver` 已独占 `/dev/ttyUSB0`。改造原则：

1. **不新开串口**，在现有节点内复用同一端口；
2. `receiveData()` 只解析 `0x5A`，保持现有遥测/TF/识别参数逻辑不变；
3. 新增 `/cmd_vel` 订阅与 50 Hz 定时器发送 `0xA6`；
4. `sendData()`（0xA5）与定时器发送（0xA6）共用一把 `std::mutex`；
5. 节点退出前发送一帧 `ENABLE=0`。

本仓库已提供可直接复制的主机侧编解码：

```text
host/rm_serial_driver_nav/nav_packet.hpp
host/rm_serial_driver_nav/nav_packet_test.cpp   # g++ 直接编译，已验证 §2 向量
```

建议改动：

- `include/rm_serial_driver/nav_packet.hpp`（新增，可直接复制上面的文件）
  - `NavPacket` 线上结构体、`NAV_HEADER/NAV_PAYLOAD_LEN/NAV_FRAME_LEN`、
    `NAV_FLAG_ENABLE`、`static_assert` 布局检查、CRC 与编码函数。
- `include/rm_serial_driver/rm_serial_driver.hpp`
  - 增加 `<mutex>`、`<geometry_msgs/msg/twist.hpp>`；
  - 成员：`nav_cmd_sub_`、`nav_timer_`、`latest_nav_cmd_`、
    `latest_nav_cmd_stamp_`、`nav_seq_`、`send_mutex_`、
    `nav_enable_`、`nav_cmd_timeout_s_`、`nav_rate_hz_`。
- `src/rm_serial_driver.cpp`
  - `getParams()` 增加 `nav_cmd_topic`（默认 `/cmd_vel`）、
    `nav_rate_hz`（50）、`nav_cmd_timeout`（0.25）、`nav_enable`（true）；
  - 构造函数创建订阅与 `create_wall_timer(1/nav_rate_hz)`；
  - 定时器回调：取最新 `/cmd_vel`，超过 `nav_cmd_timeout` 则速度置零但保持
    `ENABLE=1`；编码 `0xA6` 并加锁发送；
  - `sendData()` 的串口写也加同一把锁；
  - 析构时发一帧 `ENABLE=0`。
- `config/serial_driver.yaml`
  - 增加上述参数。

构建：

```bash
cd ~/ros_ws
colcon build --packages-select rm_serial_driver
source install/setup.bash
```

> 注意：`auto_align.service` 正在占用串口。构建不需要停止服务；运行新驱动前
> 必须先停止视觉服务（`sudo systemctl stop auto_align.service`），否则两个进程
> 会争用 `/dev/ttyUSB0`。

## 5. 验证顺序

1. 上位机单元测试：`0xA6` 编码字节与 §2 向量逐字节一致；
2. 串口环回/示波器：50 Hz、CRC 正确、`ENABLE=0` 生效；
3. C 板台架（轮子离地）：
   - SB 中位 + SA 上 + 上位机发 `vx=0.1` → 四轮方向正确；
   - 推左摇杆 → 100 ms 内退出 NAV；
   - 拔串口 → 100 ms 内退出并停车；
   - SB 拨离中位再回中位 → 重新接管；
   - 遥测 `NAV_ACTIVE` 与 C 板实际输出一致；
4. 实车低速单目标（0.2–0.3 m/s），再进入巡逻验收。

## 6. 待办

- [x] 主机侧 `nav_packet.hpp` 编码 + §2 向量单测（本仓库 `host/rm_serial_driver_nav/`）；
- [x] 修改 `~/ros_ws/src/rm_serial_driver` 并 `colcon build --packages-select rm_serial_driver`；
      原文件备份为 `*.bak-nav-20261202`；
- [x] pty 冒烟测试：50 Hz、`ENABLE=1`、`/cmd_vel` 的 (0.2, 0.1, 0.3) 正确出现在 0xA6 帧；
- [x] 以 **sentinel profile** 构建并烧录：
      `cmake -S . -B build_nav_sentinel -DCMAKE_TOOLCHAIN_FILE=cmake/Toolchain.cmake -DROBOT_PROFILE=sentinel`；
      默认 `infantry` 不适用于哨兵，烧录前必须确认 profile；
- [x] SWD 读回 `link_stats`：8 s 内 `nav_frames=116`、`tx_frames=117`，确认 C 板
      以 ~50 Hz 收到主机 0xA6；`nav_state=0`（主机 `nav_enable=false`，未接管）；
- [x] C 板台架验收（2026-12-02，轮子离地）：
      - 前进 `vx=0.1`：`wheel_ref={-25.6,+25.6,-25.6,+25.6}`，四轮反馈
        `{-18.8,+30.1,-30.6,+24.8}`，电流 `{-38,+245,-150,+549}`；
      - 左移 `vy=0.1`：`wheel_ref={+25.6,+25.6,-25.6,-25.6}`，四轮反馈
        `{+21.8,+30.8,-28.6,-20.0}`；
      - 旋转 `wz=0.5`：`wheel_ref` 四轮 `-21.8`，反馈
        `{-23.6,-21.9,-23.5,-17.2}`，电流 `{-139,+72,-183,+177}`；
      - 暂停主机驱动 0.5 s：`nav_state={engaged:0, locked_out:1}`（100 ms 超时）；
      - 推左摇杆：`nav_state={engaged:0, locked_out:1}`，底盘立即切回手动指令；
      - SB 拨离中位再回中位：`nav_state={engaged:1, locked_out:0}`；
- [x] 台架结束后已把源码与安装目录的 `nav_enable` 恢复为 `false`，并重启服务；
      当前 C 板 `nav_state` 为退出锁存，主机只发 `ENABLE=0` 心跳；
- [ ] 实车低速（轮子落地）单目标与场地巡逻验收；
- [ ] 记录真实链路延迟与 50 Hz 抖动。
