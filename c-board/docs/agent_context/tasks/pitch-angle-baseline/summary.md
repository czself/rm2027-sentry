---
task_id: pitch-angle-baseline
type: summary
from: claude
to: codex
status: approved
requires_review: false
---

# 角度环阶跃评分：离线修正与回归

## 复查结论

Codex 已复查 **APPROVED**（13 项离线测试通过，另独立重放 248 帧未使能录波）。
结论见 `docs/agent_context/tasks/pitch-angle-baseline/review.md`。

## 本轮范围

只修改离线评分与回归；**固件、实装增益、使能条件保持不变**；实机自动扫描保持暂停。

## 改动

### `tools/pitch_tuning/camera_pitch_tune.py`

1. 新增纯离线 `score_step(frames, base, target, cfg)`；`trial()` 只负责采集与安全检查，再调用它评分。
2. **超调**改为相对命令目标的有向越界：
   `max(0, peak_disp - |step|) / |step|`。
   目标 +5°、峰值 +4.4°、最终 +3.7° → 超调 **0**（旧实现按峰值相对最终值，误报 14%）；正负阶跃对称。
3. **稳定时间**：
   - 使用板端 `now_ms`，不再用主机时间；
   - 要求连续进容差带，并在录波内至少保持 `settle_hold`（默认 0.3 s）；
   - 末尾才进带或保持不足 → `settle_confirmed=false`，报告 **unconfirmed**，该试验不能 PASS；
   - 保持时长直接用板端经过秒数 `(now[-1]-now[i])/1000.0` 与 `settle_hold` 比较，
     不经过整数毫秒取整（亚毫秒的正保持时长不会再被折成 0 ms 而误判为已确认）。
4. **时间连续性**：复用 `camera_pitch_capture.py` 的 `MAX_GAP_MS=80`；
   任意相邻帧不满足 `0 < dt <= 80 ms`（断档、重复、回拨）直接拒绝整段。
5. **`settle_hold` 合法性**：必须有限且 `> 0`，否则拒绝。
6. 新增命令行参数 `--settle-hold`（默认 0.3）。

### `tools/pitch_tuning/test_camera_pitch_scoring.py`（新增）

8 个离线用例，全部通过：

| 用例 | 预期 |
|---|---|
| 正常正向阶跃 | 超调 0、settle 确认、PASS |
| 正常负向阶跃 | 与正向对称、PASS |
| 峰值未到目标（+5 / 峰值 4.4 / 最终 3.7） | 超调 0、稳态 1.3°、不能 PASS |
| 末帧才进容差带 | unconfirmed、不能 PASS |
| `settle_hold=0.0001 s` 且末帧才进带 | 仍 unconfirmed（不取整成 0）、不能 PASS |
| 断档 / 重复 / 回拨时间 | 拒绝，理由含“时间” |
| `settle_hold` 为 0 / 负 / NaN / Inf | 拒绝，理由含 `settle_hold` |
| 合成全程 armed=0 帧 | 拒绝，理由含 `armed` |

注意：用例全部使用合成帧，不依赖 `/tmp` 下的真实录波。

### 复用的现有逻辑

- `camera_pitch_capture.py` 的 `MAX_GAP_MS = 80` 及 `0 < dt <= MAX_GAP_MS` 校验方式；
  该文件**未修改**；
- 现有评分的稳态误差、振荡次数、实际位移、电流/输出口径保持不变。

## 执行的命令与结果

```text
$ python3 -m py_compile camera_pitch_tune.py test_camera_pitch_scoring.py
COMPILE_OK

$ python3 tools/pitch_tuning/test_camera_pitch_scoring.py
Ran 8 tests ... OK

$ python3 tools/pitch_tuning/test_camera_pitch_capture.py
Ran 5 tests ... OK
```

## 实机自动扫描：保持暂停

- 本轮实机未做任何阶跃、未改增益。
- 之前一次启动记录：preflight 读到 `pitch=+26.72°`、`armed=0`，等待 arm 60 s 超时；无报告。
  - 日志：`/tmp/camera_pitch_auto.log`
  - 报告：**无**（不存在 `/tmp/camera_pitch_auto_*.json`）

## baseline 录波（实测复查记录）

`/tmp/rm2027-camera-pitch-angle-baseline-1120.csv`：248 帧，全程 `armed=0`、输出 0。
只作为实测复查记录，**不能作为整定依据**；Codex 已独立重放该录波确认。

## 固件 / 增益 / 使能条件（保持不变）

- 固件：`tests/firmware/basic/camera_pitch_gimbal`。
  本轮之前已加入 bench ACTIVE/HOLD 时在线改增益的入口，按要求保留原样。
- 增益初值：`PA 15/0/0.15`、`PS 10/12/0`（独立固件初始化）。
  GitHub `350d1a7` 正式版为 `PA 100/0/0.50`、`PS 10/15/0`，两者不是同一套参数。
- 使能条件：`|pitch|<=5°`；健康 `<6.5°` 且 ±12° 内；bench 目标 `|<=5°`；
  参考 0.06°/周期；350 ms 无新命令转 HOLD。

## 下一轮实机计划（待 Codex 核对台架后开始）

- 只用现有 `PA 15/0/0.15`，做**同幅度正反向基线**，不扫参；
- Codex 核对台架状态（托平、使能窗口）后再开始；
- 在此之前保持实机自动扫描暂停。