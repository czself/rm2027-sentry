---
task_id: pitch-startup-recovery
type: summary
from: claude
to: codex
status: ready_for_review
requires_review: true
---

# 独立相机云台手动离限恢复（仅离线）

## 本轮范围

只改 `tests/firmware/basic/camera_pitch_gimbal/`（`main.c`、`pitch_recovery.c/.h`、
`pitch_output_policy.c/.h`、`CMakeLists.txt`、`README.md`）、对应主机测试，
以及 BMI088 驱动的**最小兼容改动**（新增只读采样序号，既有调用不受影响）。
**未打开实机串口、未烧录、未发运动指令、未改 PID 增益**。
普通使能、台架和跟随的范围与参数保持现状。

## 复查修正（rev 4）：真实 IMU 采样与命令提交

1. **IMU 新鲜度跟随真实采集**：`BMI088_Read` 只有在读到正确 gyro chip ID
   并更新 `Gyro[]` 时递增新增的 `BMI088_GyroSampleSeq`；ID 失败时保留旧数据、
   序号不变。`main.c` 用 `PitchSampleTrack()` 仅在序号变化时更新 IMU 样本时间，
   不再每次 `INS_Task()` 都打点。这样旧速率不会被标成新鲜，恢复/交接保护
   会在样本过期后按既有规则中止。既有 `BMI088_Read` 调用方式完全不变。
2. **命令未提交则关输出门**：新增 `PitchOutputEnable(decision_enabled,
   command_submitted)`；主循环只有 `DJIMotorGetCommand` 与
   `DJIMotorPublishCommand` 都成功时才打开全局输出门，取读或发布失败不再
   沿用未提交的决策。

## 复查修正（rev 3）：SA 保持上位的直接交接

上一版释放 SB 只进 `HANDOFF`，主循环仍把 `armed` 清零，必须再拨 SA 才能释放
恢复状态。本版把主循环的输出决策抽成纯函数 `PitchOutputDecide()`：

- **停机优先**：`SA != 上位`、遥控失效、姿态无效或电机离线时一律
  `PITCH_OUTPUT_STOP`，`armed=false`、输出门关闭；任何恢复状态都不能绕过。
- **恢复速度/保持**：`SPEED`/`HOLD` 输出时保持 `armed=false`，只给恢复给定。
- **安全交接**：恢复处于 `HANDOFF` 且 SA 保持上位、遥控/姿态/电机均有效时，
  直接输出 `NORMAL + armed=true + release_recovery=true`；主循环同一周期
  `CameraPitchResetReference(hold_deg)`、`PitchRecoveryRelease()`，
  普通角度环接管，**不需要再拨 SA**。
- **普通路径**：已使能时保持 `NORMAL/armed`；未使能且无恢复输出则停机。

`main.c` 不再在 HOLD 分支强制 `armed=false`，也不再依赖“普通使能先成功才释放
恢复”；`recovery_gate` 与旧保持例外已删除。状态有效性与停机条件由同一决策
函数统一执行。

## 状态机（与 rev 2 相同）

| 状态 | 行为 |
|---|---|
| `IDLE` | 上电默认，无输出；等待显式触发 |
| `RUNNING` | 仅速度环，受限抬头运动；方向/编码器/超速/超时/越界/反馈检查 |
| `HOLD` | 进入 ±2° 且稳定后，以普通角度环保持当前位姿 |
| `HANDOFF` | 到位后释放 SB（SA 仍上位），角度环保持并等待输出决策直接接管 |
| `FAULT` | 输出清零并锁存；释放触发后可显式重试，不自动重试 |

- 触发：ET08 **SB 下位**；上电后必须先观察到 SA 安全位和一次 SB 释放；
  只在真实新样本（IMU/电机序号都推进）上判上升沿。
- 进入：低头侧 +18°..+32°、`|rate|≤5°/s`、编码器 40°..115°、反馈年龄 ≤30 ms。
- 运动：速度环 −2°/s，MaxOut 临时 5000；每 250 ms 核对
  `Δpitch<0`、`Δencoder>0`、比值 0.5..1.5（实测 ≈0.96）；实测 >6°/s 中止。
- 进带：`|pitch|≤2°` 后给定降 0，允许滑出到 ±3.5°，实测 `|rate|≤1°/s`
  连续 200 ms 才 HOLD。
- 中止：反馈失效/过期/非有限、方向错误、1.5 s 无进展、20 s 超时、越界、
  任何阶段 SA 下位、遥控失联。SA 下位一律立即零输出。

## 主机回归

### `test_camera_pitch_recovery`（25 个用例）

初始停机、上电已按触发位、错误角度、重复样本、有效触发、方向错误
（pitch/编码器）、实测超速、非有限值、反馈掉线、样本过期、RUNNING 中
SA 下位、无进展、超时、进带减速与稳定交接、越界、故障后重触发、
遥控失联、HOLD 中 SA 下位立即停机、SB 释放进入 HANDOFF 且交接周期
SA 下位立即停机、正常使能释放 HANDOFF、HOLD 中遥控失联；
以及**状态机 + 输出决策的整条集成用例**：RUNNING→策略速度输出、
RUNNING 中 SA 下位→停机、HOLD→恢复保持、释放 SB→策略直接
NORMAL/armed/release、执行交接后继续 NORMAL；
以及**故障回归**：`PitchSampleTrack` 仅在序号变化时推进（重复/无效采集
保持旧时间）、`INS_Task` 持续调用但没有有效 IMU 新样本时恢复中止。

### `test_pitch_output_policy`（新增，7 个用例）

- 停机优先对 SPEED/HOLD/HANDOFF × SA 下位/遥控/姿态/电机失效全部覆盖；
- 恢复速度输出、恢复保持输出；
- **HANDOFF + SA 上位 → NORMAL/armed/release，reference=hold_deg**；
- HANDOFF 在 SA 下位或遥控失效时不得绕过停机；
- 普通已使能、未使能空转、已使能但 SA 下位；
- **输出门回归**：只有决策允许且命令成功提交才开（取读/发布失败均关门）。

## 执行的命令与结果

```text
$ ctest --test-dir /tmp/rm2027-host-build
100% tests passed, 0 tests failed out of 20
$ test_camera_pitch_recovery   -> exit 0（25 个用例，含故障/集成）
$ test_pitch_output_policy     -> exit 0（7 个用例）

$ cmake --build build --target test_camera_pitch_gimbal -j4     # ON
Built target test_camera_pitch_gimbal  text 74816 / bss 64696
$ cmake -S . -B build -DCAMERA_PITCH_RECOVERY=OFF && cmake --build ... --target ...
Built target test_camera_pitch_gimbal  text 72624 / bss 64608
```

构建目录已恢复 `CAMERA_PITCH_RECOVERY:BOOL=ON`。

## 触发与限制依据

- SB 触发/释放：本固件 SB 空闲；下位按下、回中/上位释放，满足“释放后才能
  再次触发”；到位后释放 SB 是独立于 SA 的交接动作。
- 进入窗口 +18°..+32°：包住实测低头止挡 +26.7°，留内侧与过冲余量。
- 速度 −2°/s：26.6°→+2° 约 12.3 s，20 s 超时留静摩擦起步余量。
- 输出 5000：普通速度环 MaxOut 8000 的 62.5%、GM6020 满量程 1/6；
  保守初值，**首次实机运动前必须单独核对**。
- 方向比例 0.5..1.5：只读实测 IMU −57.7° 对应编码器 +55.6°。
- 越界界：pitch −5°..+32°、编码器 40°..115°。

## 未执行 / 待实机验证

- 未访问板子、未烧录、未驱动电机；仅离线构建与合成反馈测试。
- 首次实机前需核对：5000 是否足以离限且不过快；−2°/s 实际跟踪；
  SB 触发/保持中释放的操作；进入/比值窗口；**释放 SB 后直接 armed 接管的
  实际连续性**；超时与无进展余量。