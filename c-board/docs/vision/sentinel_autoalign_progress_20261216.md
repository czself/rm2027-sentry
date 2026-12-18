# RM2027 哨兵自动跟随与弹道补偿定版记录（2026-12-16—18）

截至 **2026-12-18**，响应提速固件已烧录并通过真实 STM32 验证，完成升级版 1D/2D、动态移动目标与加长灯条拷机。本文保留 12 月 16 日验收作为对照；当前视觉配置以第 3.3 节为准。固件仍默认关闭弹道补偿与自动投送，剩余人工/物理签核见第 7 节。

## 1. 主仓库、环境与构建入口

| 项目 | 定版状态 |
| --- | --- |
| 主仓库 | `/home/sz/coderepo/rm2027-sentry/c-board`，分支 `main` |
| 正式哨兵构建 | `build-sentinel`，`ROBOT_PROFILE=sentinel` |
| 正式产物 | `build-sentinel/output/app.bin`，**119,608 B**，已烧录并在真实 STM32 验证；同目录提供 `app.elf` / `app.hex` |
| 主机单测 | `build-host`：**24/24 CTest 通过**；新增第 24 项 `gimbal_lead`，**567 项检查**；`gimbal_units` **366 项检查** |
| 步兵兼容性 | `ROBOT_PROFILE=infantry` 独立构建通过，未改动哨兵构建配置 |
| 视觉上位机 | `myself@10.101.4.69`；ROS2 Humble；工作空间 `/home/myself/ros_ws` |
| 视觉服务 | `auto_aim.service`，`ROS_LOCALHOST_ONLY=1` |
| 实时图传 | [http://10.101.4.69:8080](http://10.101.4.69:8080) |
| 验收脚本 | `tools/pitch_tuning/verify_gimbal_acceptance.py`：`--1d`、`--2d`、`--spin`、`--restore-axis-p` |
| Codex 协作会话 | `01a27dee-8697-79b0-a6cf-c852d3bcea41`；模型 `gpt-6.1-sol`；effort `ultra` |

### 1.1 日常构建与单测

```sh
cd /home/sz/coderepo/rm2027-sentry/c-board
cmake -S . -B build-sentinel -DROBOT_PROFILE=sentinel
cmake --build build-sentinel -j
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure
```

步兵 profile 使用独立目录验证，避免覆盖正式哨兵配置：

```sh
cmake -S . -B /tmp/rm2027-infantry-ballistic -DROBOT_PROFILE=infantry -DCMAKE_BUILD_TYPE=Debug
cmake --build /tmp/rm2027-infantry-ballistic --target app.elf -j4
```

### 1.2 人工复核后的正式烧录入口

```sh
cmake --build build-sentinel --target upload
```

## 2. C 板 Sentinel 最终参数（无雷达配置）

以下参数已固化在 `applications/robot/config/profiles/sentinel_config.h`；通用默认值及 profile 覆盖保护位于 `applications/robot/config/robot_config.h`。

### 2.1 Pitch 前馈、PID 与机械保护

| 前馈参数 | 定版值 |
| --- | --- |
| `PITCH_GRAVITY_FF_K` | `-2700.0f` |
| `PITCH_SPRING_FF_K` | `260.0f` |
| `PITCH_GRAVITY_FF_MAX` | `9000.0f` |
| `PITCH_GRAVITY_HORIZONTAL_DEG` | `0.0f` |

| 控制环 | 在线命令 | Kp | Ki | Kd |
| --- | --- | ---: | ---: | ---: |
| Pitch 角度环 | `PA` | 60.0 | 0.0 | 0.60 |
| Pitch 速度环 | `PS` | 55.0 | 75.0 | 0.0 |
| Yaw 角度环 | `YA` | 32.0 | 0.0 | 0.95 |
| Yaw 速度环 | `YS` | 200.0 | 15.0 | 0.0 |

响应提速配置为 **`YAW_SPEED_MAX_OUT = 22000.0f`**；有效 Yaw 基座前馈余量限制为 **8000**，保证 **PID + FF ≤ 30000**。上述 PID、Pitch 前馈、`VD 30` 与 `BC` 默认关闭状态保持不变。

| Pitch 限位 | 定版值 |
| --- | --- |
| `GIMBAL_PITCH_MIN_DEG` | `-13.0f` |
| `GIMBAL_PITCH_MAX_DEG` | `16.5f` |
| 无雷达物理抬头止点 | 实测约 **-13.40°**；软限位留 **0.40°** 余量 |

IMU Pitch 的符号为 **抬头负、低头正**。拆雷达后速度环 Ki 从 55 提升至 75，用于改善静摩擦收尾；其余上述 PID 与前馈保持定版值。

### 2.2 视觉参考推进、延迟与 INS

| 参数/项目 | 定版值与状态 |
| --- | --- |
| `VISION_MAX_RATE_DEG_S` | `800.0f`，Yaw 参考推进上限，°/s |
| `VISION_MAX_RATE_PITCH_DEG_S` | `540.0f`，Pitch 参考推进上限，°/s |
| `VISION_TARGET_LEAD_MS` | `45U`，世界系目标角速度前瞻 |
| `VISION_LEAD_EXTRAP_ENABLE` | `1U`，启用有界帧间外推 |
| `VISION_LATENCY_COMP_MS` | `30U`，捕获时刻姿态对齐延迟 |
| `SENTINEL_TARGET_SWITCH_LOCK_FRAMES` | `1U`，上位机确认跟踪后立即接管 |
| `INS_MOUNT_YAW_DEG` | `180.0f`，补偿 C 板绕 Z 轴重装 |
| BMI088 标定 | 在线陀螺零偏标定启用；实测 Yaw 漂移 **+0.0014°/s** |

INS 安装旋转同时用于初始加速度姿态解算与运行时陀螺/加速度。云台保留 200Hz、32 点 IMU 历史环及插值，将视觉相对角对齐到捕获时刻姿态。

新增纯 C 模块 `gimbal_lead.h`，在 trim/弹道补偿前估计目标世界系角速度，并在跳变、换目标或失联时重置。5ms 外推通过 `DJIMotorRefineAngleReference()` 修正参考，**不续期原有 100ms 控制命令租约**。在线 `VL <lead_ms>` 接受 0–150ms；`VL 0` 关闭速度前瞻与外推。当 `BC 1` 且 `VL > 0` 时，`Gimbal_BallisticSolve()` 返回的投送体飞行时间也加入前瞻时间。

### 2.3 USART6 带宽与收发

| 项目 | 定版值/结果 |
| --- | --- |
| 串口 | USART6，115200，8N1 |
| 帧格式 | 54 个小端 float + `00 00 80 7f` 尾标，共 **220 B** |
| `ROBOT_TUNING_TASK_PERIOD_MS` | **`30U`**，约 **33.3Hz**；步兵默认仍为 20ms |
| 发送带宽 | 约 **7333 B/s**，占 115200 8N1 有效字节带宽约 **63.6%** |
| RX | **512 B 循环 DMA**、双快照与多行有序解析 |
| 实板结果 | 2D 全套 **62s / 12 次试验，0 dropped frames** |

原 20ms / 50Hz 的 220B 遥测约占 95.5% 带宽，Horco USB-CDC 双向收发易出现残片。改为 30ms 后，满速 RX 一周期约 345.6B，保守按 **346B < 512B**；环容量约覆盖 44.4ms，额外调度/复制余量约 14.4ms。溢出时仍保留丢弃半行并按分隔符重同步的保护。

脚本支持首帧残片同步、单帧丢包容错、长片段末尾合法帧恢复及累计 `dropped_frames` 统计；连续 5 个坏帧或合法帧 watchdog 超时才中断。30ms 发帧与当前采样、切轴、最少 5 帧检查及 0.35s watchdog 已完成离线兼容性验证。

### 2.4 投送体重力下坠仰角补偿

| 参数 | 定版默认值 |
| --- | --- |
| `VISION_BALLISTIC_COMP_ENABLE` | **`0U`**，光轴台架模式关闭补偿 |
| `VISION_BALLISTIC_DEFAULT_SPEED_MPS` | Sentinel 使用 `SENTINEL_FALLBACK_PELLET_SPEED_MPS`，**15.0m/s** |
| `VISION_BALLISTIC_AIR_DRAG_K` | **`0.025f`**，单位 1/m |
| `VISION_BALLISTIC_MAX_COMP_DEG` | **`15.0f`** |

纯 C 求解器 `Gimbal_BallisticSolve()` 位于 `applications/robot/gimbal/gimbal_units.h`，同时返回仰角补偿与飞行时间；原 `Gimbal_BallisticPitchCompDeg()` 保留为兼容包装。`gimbal.c` 在锁存视觉参考时使用捕获时刻 `base_pitch_deg` 将目标投影到世界水平距离/高度，再叠加负向 IMU Pitch 仰角补偿；原有软限位继续生效。

在线速度覆盖为 0 时，哨兵通过 `RefreshSentinelReferee()` 在视觉参考锁存路径刷新裁判速度；不可用或非法速度回退到 15.0m/s，刷新不依赖诊断日志周期。显式速度覆盖大于 0 时优先使用覆盖值。运行参数在临界区内读写，并通过版本号校验与参考失效机制，避免旧计算覆盖新 `BC` 设置。

`BC` 已完成实板参考角切换验证（见第 5.3 节）。实际初速、管轴/光轴偏置及弹着点仍须按第 7 节完成物理签核，再固化比赛补偿开关。

## 3. 视觉上位机定版升级与白天验证

### 3.1 12 月 16 日检测器、跟踪器与服务基线

| 文件/配置 | 已验证改动与效果 |
| --- | --- |
| `armor_detector/src/detector.cpp` | 颜色通道增强 `max(gray, color_diff)`，并增加巨型色块尺寸预筛与色彩主导筛选，判据见下文 |
| 检测时延与误检 | 白天时延从 **97.3ms** 降至约 **3.1ms**；窗户/眩光误检为 **0** |
| `node_params.yaml`：`allow_blank_armor` | **`false`**；官方数字装甲板识别约 **99%** |
| `tracker.tracking_thres` | **`1`** |
| `tracker.lost_time_thres` | **`0.20`** |
| `tracker.max_match_distance` | **`0.8`**；目标切换/回锁反应 **90–120ms** |
| `armor_tracker/src/tracker_node.cpp` | z 位置过滤上限由 **1.2m** 放宽至 **2.5m**，适配远距离及坡道高目标 |
| `/etc/systemd/system/auto_aim.service.d/localhost.conf` | 移除 `nm-online` 的 **30s** 冷启动阻塞，改为 `sleep 1` 配合 `ROS_LOCALHOST_ONLY=1`；设置 **`RestartSec=2s`** |

检测器前置剔除 `width>120 || height>220` 的巨型色块，色彩主导筛选判据为 `abs(sum_r-sum_b) >= 18*inside_cnt`。

### 3.2 12 月 16 日白天 8s 拷机结果

| 指标 | 实测结果 |
| --- | --- |
| 取流/检测频率 | **60.0Hz** |
| 检出 | **481/481（100%）** |
| 多目标误检 | **0** |
| 跟踪 | **480/480** |
| 位置均值 `(x, y, z)` | **(2.7113m, +0.2mm, +0.2mm)** |
| 位置标准差 `(x, y, z)` | **(7.5mm, 0.3mm, 0.1mm)** |

### 3.3 12 月 18 日视觉上位机最终配置（10.101.4.69）

以下为当前定版，替代第 3.1 节中的历史检测/匹配参数：

| 文件 | 最终验证改动 |
| --- | --- |
| `detector.cpp` | **1.0× `color_diff`** 增强，避免灯条膨胀，MLP 识别约 99%；核心区 + 外扩 **3px halo** 色度检查：内部 **≥22**、halo **≥18**；只保留匹配 `detect_color` 且 `length >= 10.0` 的灯条；`containLight` 忽略异色及 `<40%` 长度的小反光 |
| `number_classifier.cpp` | 暗板倾斜兜底要求 **`roi_gray_std >= 18.0`** 且灯条长度 **≥12.0**；30–50° 倾斜装甲板 **100%** 检出，同时拒绝地板 `s=5` 与反光 `s=9` |

`node_params.yaml` 最终值：

| 参数 | 值 |
| --- | --- |
| `exposure_time` / `gain` | **5000.0 / 15.0** |
| `binary_thres` | **150** |
| `allow_blank_armor` / `classifier_threshold` | **true / 0.40** |
| `light.min_ratio` / `light.max_ratio` / `light.max_angle` | **0.06 / 0.55 / 55.0** |
| `armor.min_light_ratio` / `armor.min_small_center_distance` / `armor.max_angle` | **0.35 / 0.8 / 45.0** |
| `max_match_distance` / `max_match_yaw_diff` | **1.2 / 1.5** |

## 4. 可复用实板验收入口与判定口径

脚本默认连接 `/dev/ttyACM0`，115200 8N1；`--hold` 默认为 1.0s，`--window` 默认为 1.2s。以下命令在主仓库根目录执行：

```sh
python3 tools/pitch_tuning/verify_gimbal_acceptance.py --1d --restore-axis-p
python3 tools/pitch_tuning/verify_gimbal_acceptance.py --2d --restore-axis-p
python3 tools/pitch_tuning/verify_gimbal_acceptance.py --spin --restore-axis-p
```

| 参数 | 行为 |
| --- | --- |
| `--1d` | Yaw 偏移 `(+10,+15,+19,-10,-15,-19)`；Pitch 偏移 `(-10,-14,+8,+10)`；位移后释放，测回锁或出界保持 |
| `--2d` | 六角 `(dy,dp)=(-12,-12),(-12,+9),(+12,-12),(+12,+9),(+20,-14),(-20,+10)`；PG/YG 单次多行写入，PGR/YGR 单次多行释放 |
| `--spin` | 被动记录 Yaw 2.5s、Pitch 2.5s，切轴预热另计；不发 PG/YG 激励；输出 `wz`、`base_rate_est`、Yaw offset 跨度及误差/电流统计 |
| `--restore-axis-p` | 退出时将遥测源恢复为 `AXIS P` |

1D/2D 的工况角均为**相对视觉基线的偏移**：Pitch 实际命令为 `clamp(baseline_p + dp, -13.0, 16.5)`，日志保留 `requested_delta` / `effective_pitch`。54 路帧一次只包含一个轴，2D 相同六角分别采 Y/P，共 12 次试验；两轴数据来自分次重复试验。切轴使用丢弃预热帧及 PID 指纹确认。

| 指标 | 定义 |
| --- | --- |
| `react` | 释放后向基线回移达到 0.2° 的首次时刻 |
| `move` | 从开始回移到首次进入基线 ±0.8° 的时间 |
| `set` | 从释放到进入 ±0.8° 并持续至窗口结束，且持续至少 0.2s 的时间 |
| `ov` | 沿回锁方向越过基线的最大角度 |
| `err` | 最终姿态相对基线的误差；日志另提供相对当前参考的 `final_control_error_deg` |
| `gmax` / `gstd` | 释放观察窗内陀螺绝对峰值 / 末尾 0.3s 陀螺标准差，单位 °/s |

脚本以参考与实际角共同判定 `relocked_inferred` / `held_inferred`；遥测中无 TRACKING 位。恢复基线容差为 1.2°；每帧检查 `estop==0`、被采样轴 `|gyro|<500°/s` 及遥控/安全状态。退出时 `finally` 发送 `PGR` / `YGR`，完成 flush 并关闭串口。

## 5. 实板验收结果（2026-12-16—18）

### 5.1 12 月 16 日 1D 边缘切入：`--1d`

距离 **2.68m**，退出码 **0**，累计 **4 drops**。

| 轴与工况 | react | set | ov | 最终误差/状态 |
| --- | --- | --- | --- | --- |
| Yaw：±10°、±15°、-19° | **90–120ms** | **210–300ms** | **0.00–0.06°** | `abs(err)≤0.06°`，回锁通过 |
| Yaw：+19°，出视野 | — | — | **0.00°** | 原地保持通过 |
| Pitch：-10°、-14°、+8°、+10° | **90–270ms** | **210–390ms** | **0.00°** | 回锁通过 |

### 5.2 12 月 16 日 2D 六角：`--2d`

距离 **2.68m**，**12 次试验 / 62s**，退出码 **0**，累计 **0 drops**。五个视野内角点均干净回锁；出视野角点为 **`dy=+20, dp=-14`**。

| 轴/工况 | react | set | ov | 误差与稳定性 |
| --- | --- | --- | --- | --- |
| Yaw，五个视野内角点 | **90–120ms** | **210–420ms** | **0.00–1.02°** | `abs(err)≤0.07°` |
| Pitch，五个视野内角点 | — | **180–450ms** | **0.00°** | — |
| 出视野角点 `(+20,-14)` | — | — | Pitch **0.00°** | 稳定保持，`gmax≤1.49°/s` |

**Pitch 六个角点全部 `ov=0.00°`**，Pitch 的 `gstd` 范围为 **0.65–1.17°/s**；五个视野内角点的回锁与一个视野外角点的保持均通过。

### 5.3 12 月 16 日在线弹道补偿参考角切换

距离 **2.711m**，光轴模式基线参考角 **+6.318°**。下表补偿增量相对该基线计算，负值表示抬头；记录的是实板参考角响应，实际弹着点签核见第 7 节。

| 在线命令 | 实测 Pitch ref | 实测增量 | 理论增量 | 差值绝对值 | ref_std | gstd |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `BC 1 15 0.025` | +2.656° | -3.662° | -3.699° | **0.037°** | 0.026° | 0.40°/s |
| `BC 1 25 0.025` | +4.878° | -1.440° | -1.492° | **0.052°** | 0.011° | 0.44°/s |
| `BC 1 15 0`，真空模型 | +3.013° | -3.305° | -3.339° | **0.034°** | 0.040° | 0.51°/s |
| `BC 1 0 0.025`，回退 15m/s | +2.709° | -3.609° | -3.699° | **0.090°** | — | 0.54°/s |
| `BC 0` | **+6.318°** | 平滑恢复光轴基线 | — | — | **0.012°** | — |

### 5.4 12 月 16 日无雷达小陀螺自动跟随：`--spin`

距离 **2.765m**，满速小陀螺 **`wz = 7.22 rad/s`**（单窗展开跨度 `~800°`，`base_rate_est ≈ 5.66 rad/s`），退出码 **0**，**0 drops**。

| 观测源 | 轴 | 误差均值 | 误差抖动 (std) | 最大瞬时误差 | 备注 |
| --- | --- | ---: | ---: | ---: | --- |
| C 板 `--spin` | Yaw | **-0.005°** | **0.094°** | 0.195° | 电流峰值 3272，0 丢帧 |
| C 板 `--spin` | Pitch | **+0.019°** | **0.194°** | 0.457° | 电流峰值 2806，0 丢帧 |
| 视觉上位机（5s，`binary_thres=185`） | Yaw | **-0.003°** | **0.086°** | 0.184° | 检出 273/300 (91.0%)，0 误检 |
| 视觉上位机（5s，`binary_thres=185`） | Pitch | **+0.001°** | **0.168°** | 0.510° | 跟踪 272/299 (91.0%) |

> 历史记录：12 月 16 日傍晚暗光复测中，`binary_thres=105` 因灯条蓝光晕膨胀出现漏检（44%）；当时调整为 185 后检出率回升至 **91.0%（静止/微调 195 达 98.9%）**且 0 误检。12 月 18 日更新增强/色度筛选后，当前阈值为 **150**，见第 3.3 节。

### 5.5 12 月 18 日升级固件 1D：`--1d`

退出码 **0**，累计 **2 drops**。

| 工况 | react | set | ov | 其他结果 |
| --- | --- | --- | --- | --- |
| Y +10° | **60ms** | **210ms** | **0.15°** | — |
| Y -10° | — | **210ms** | **0.02°** | — |
| Y -15° / -19° | — | **270ms** | — | `gmax=144–171°/s`，`abs(err)≤0.05°` |
| Y +19°，出视野 | — | — | **0.00°** | 稳定保持 |
| Pitch 全部工况 | — | P +10°：**300ms** | **全部 0.00°** | — |

### 5.6 12 月 18 日升级固件 2D Yaw 角点：`--2d`

累计 **0 drops**。

| `(dy, dp)` | set | ov | err / 保持稳定性 |
| --- | --- | --- | --- |
| `(+12, -12)` | **210ms**（原 420ms） | **0.51°** | **+0.001°** |
| `(+12, +9)` | **240ms** | — | **-0.019°** |
| `(+20, -14)`，出视野 | — | — | 稳定保持，`gmax=1.43°/s` |

### 5.7 12 月 18 日真实动态移动目标

**VL 45ms + Yaw 22000**，记录 **12s**，距离 **2.05–2.51m**，包含 **20.6° 边缘切入**。

| 指标 | 升级前 | 升级后 |
| --- | ---: | ---: |
| 视觉 Yaw 误差 p50 | 0.452° | **0.150°** |
| 视觉 Yaw 误差 p90 | 2.138° | **1.319°** |
| C 板 Yaw 控制误差 p90 | 1.240° | **0.062°** |

Yaw 陀螺峰值 **179.8°/s**，电流峰值 **16447**（遥测原始值）；视觉 Pitch 误差 p90 **0.676°**，多目标误检 **0**。

### 5.8 12 月 18 日加长装甲板 LED 灯条 12s 拷机

距离 **1.54m**，Pitch **-10.65°**。

| 指标 | 实测结果 |
| --- | --- |
| 检出与跟踪 | **718/718（100.0%，59.8Hz）** |
| drops / FPs | **0 / 0** |
| 分类输出 | **`5: 99.1%`** |
| 时延 | **2.92ms** |
| 视觉 Yaw / Pitch | **-0.021±0.012° / +0.001±0.011°** |
| C 板 Yaw / Pitch 控制误差 | **-0.012±0.011° / +0.001±0.009°** |

## 6. USART6 在线命令完整参考

命令通过 USART6 的 RX 输入，115200 8N1，以 LF 或 CRLF 结束一行；循环 DMA 支持一次写入多行。在线修改只作用于 RAM，重新上电后按固件配置初始化。下表的角度均为度，PID 参数顺序均为 Kp / Ki / Kd。

| 命令 | 参数与含义 | 保留规则/约束 |
| --- | --- | --- |
| `PA <kp> <ki> <kd>` | Pitch 角度环 PID；定版 `PA 60 0 0.60` | 修改后清该 PID 内部状态 |
| `PS <kp> <ki> <kd>` | Pitch 速度环 PID；定版 `PS 55 75 0` | 修改后清该 PID 内部状态 |
| `YA <kp> <ki> <kd>` | Yaw 角度环 PID；定版 `YA 32 0 0.95` | 修改后清该 PID 内部状态 |
| `YS <kp> <ki> <kd>` | Yaw 速度环 PID；定版 `YS 200 15 0` | 修改后清该 PID 内部状态 |
| `PR` | 清 Pitch 角度/速度/电流 PID 的内部状态 | **不恢复默认增益** |
| `PF <kg> [horizontal_deg [ks]]` | 重力前馈、水平零位、弹性刚度；定版 `PF -2700 0 260` | 1 参数仅改 kg；2 参数保留 ks；3 参数全改；`abs(kg)≤9000`、`abs(horizontal_deg)≤45`、`abs(ks)≤1000` |
| `VD <ms>` | 视觉捕获时刻延迟补偿；定版 `VD 30` | 范围 0–150ms；使视觉参考重新锁存 |
| `VL <ms>` | 世界系目标角速度前瞻；定版 `VL 45` | 范围 0–150ms；0 关闭速度前瞻与外推；`BC 1` 且 `VL > 0` 时额外加入弹道飞行时间；更新使视觉参考重新锁存 |
| `BC <enable> [speed_mps [drag_k]]` | 重力下坠补偿开关、弹速覆盖、阻力系数；示例 `BC 1 15 0.025` | enable=0 关闭，有限非零值开启；省略项保留当前值；speed=0 用裁判/回退，显式 speed 为 5–100m/s；drag 为 0–0.5/m |
| `PT <deg>` | Pitch 光轴/管轴对准偏置 | 保留 Yaw trim；范围 ±10°，正值使 Pitch 参考增加 |
| `YT <deg>` | Yaw 光轴/管轴对准偏置 | 保留 Pitch trim；范围 ±10°，按 IMU Yaw 参考方向叠加 |
| `PG <deg>` | 台架 **绝对 IMU Pitch** 参考 | 输出必须已使能；实际参考受 `[-13.0°,16.5°]` 软限位约束；与脚本的相对 dp 含义不同 |
| `PGR` | 取消 PG 台架参考覆盖 | 恢复正常仲裁，**不是回零命令**；Pitch 摇杆输入或停机也会取消覆盖 |
| `YG <delta_deg>` | 台架 Yaw 相对偏移 | 执行时当前 IMU 累计 Yaw + delta；范围 ±60°；重复发送会再次相对当前姿态计算 |
| `YGR` | 取消 YG 台架参考覆盖 | 恢复正常仲裁，**不是回零命令**；Yaw 摇杆输入或停机也会取消覆盖 |
| `AXIS P` / `AXIS Y` | 选择 54 路遥测对应 Pitch / Yaw | 仅切换遥测轴，不改变控制模式或 PID |

`BC` 按 3 参数、2 参数、1 参数的顺序解析，规则与 `PF` 一致：`BC 1` 只开启并保留弹速覆盖/阻力；`BC 1 25` 更新弹速但保留阻力；`BC 1 0 0.025` 明确切回裁判/回退速度。修改 `BC` 会使视觉参考失效后重新计算，关闭时平滑恢复光轴参考。

## 7. 赛前人工/物理签核清单

已完成项与剩余人工/物理签核如下：

- [x] **无雷达小陀螺自动跟随（SPIN_AIM，SB UP/上位）**：已通过 `verify_gimbal_acceptance.py --spin --restore-axis-p`（见 5.4 节，0 丢帧，Yaw `-0.005±0.094°`、Pitch `+0.019±0.194°`）。
- [x] **真实动态目标**：12 月 18 日已完成手持装甲板动态跨视野与 20.6° 边缘切入验证（见 5.7 节）；VL 45ms 下视觉 Yaw p50 为 0.150°、C 板 Yaw 控制 p90 为 0.062°，0 多目标误检。
- [ ] **初速、管轴与弹着点**：测速实际出口初速（m/s），用 `PT` / `YT` 标定管轴与光轴偏置，再以 `BC 1 <speed> 0.025` 验证实际弹着点。完成后在 `sentinel_config.h` 固化 `VISION_BALLISTIC_COMP_ENABLE = 1U` 与实测 `SENTINEL_FALLBACK_PELLET_SPEED_MPS`。
- [ ] **正式比赛颜色与目标策略**：核对 `ROBOT_RIVAL_COLOR`、上位机 `detect_color` 或裁判链路，并确认 `SENTINEL_TARGET_POLICY = SENTINEL_TARGET_POLICY_RIVAL_ONLY`。
- [ ] **自动投送最终授权**：当前 `SENTINEL_AUTO_DELIVER_ENABLED = 0U`；仅在安全与实弹签核完成后，按项目授权门控流程开启 `SENTINEL_AUTO_DELIVER_ENABLED = 1U`。
