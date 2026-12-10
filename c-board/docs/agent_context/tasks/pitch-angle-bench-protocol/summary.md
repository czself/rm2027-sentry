---
task_id: pitch-angle-bench-protocol
type: summary
from: claude
to: codex
status: ready_for_review
requires_review: true
---

# 台架基线指令：PB 编码、回读确认与中止条件（仅离线）

## 本轮范围

只改 `tools/pitch_tuning/camera_pitch_tune.py` 与 `test_camera_pitch_baseline.py`。
**未访问板子、未烧录、未改保护、未写增益、未启动自动扫描**；固件、实装参数
（PA 15/0/0.15、PS 10/12/0）和使能条件全部原样，通电试验保持暂停。

## 复查反馈修正（rev 2）

针对 `review.md` 第二版的三点：

1. **ACTIVE 断档中止**：`Link` 记录 `gap_count`；相邻板端时间 `dt > 80 ms`
   时该帧作废、`last=None`、`gap_count += 1`，但用其时间重新对齐后续帧
   （空闲监视可继续）。`send_and_confirm` / `keep_active` / `keep_base`
   每次循环都对比 `gap_count`，一旦变化立即中止、不再续发；`trial` 直接
   失败，**不回基准、不进入下一次运动**。断档后的下一连续帧只恢复遥测，
   不会续跑本次动作。
2. **确认路径边界**：`send_and_confirm` 对已 ACTIVE 的新帧统一调用
   `state_error()`（非有限值拒绝、`|pitch| >= 6.5°`、`|rate| >= 15°/s`
   拒绝），不再维护第二套阈值判断。
3. **回基准实测确认**：`keep_base()` 在 `goal` 回读之外，还要求
   `ref`（参考角）与 `pitch`（实测角）都回到基准
   （容差 0.1° / 0.2°）。固定 0.5 s 仅为最低观察时间，超时 3 s；
   未返回则报“回基准未确认（ref=.. pitch=..）”，trial 不评分。

## 改动（`camera_pitch_tune.py`）

### 1. 统一 PB 编码，消除裸命令

`bench_command(deg)`：`deg=None` → `"PB HOLD"`，否则 `"PB <毫度>"`；
`trial()`、`keep_active()`、`hold()`、`run_auto()` 全部经它发送。
`PA/PS/CV` 调参命令保持原样。

### 2. 精确分帧、时序与断档（rev 1 + rev 2）

- `Link` 复用 `camera_pitch_capture.FrameDecoder`，只输出 22 路且通过
  `plausible()` 的帧；`plausible` 要求 `bench_state ∈ {0,1,2}`。
- `dt <= 0`（重复/回拨）丢弃，不更新 `last`/新鲜度；
  `dt > 80 ms`（断档）作废该帧、清空 `last`、`gap_count += 1` 并重新对齐。
- `fresh_frame()` 只接受最近 0.25 s 内通过上述校验的帧。

### 3. 首次发送前的核对

新鲜遥测、`armed=1`、`bench_state`（HOLD 拒绝；OFF 时要求 `following=0`
且 `|pitch|≤2°`）、`|target|≤5°` 且在参考窗口内；失败时零发送。

### 4. 发送后必须回读确认（rev 2：统一边界）

`send_and_confirm()` 只认发送后新帧；`bench_state=1` 且 `goal` 回读匹配后，
再调用 `state_error()` 复核同一套边界。掉使能、转 HOLD、断档立即中止；
板端尚未处理到指令时继续等待；超时区分“未进入 ACTIVE”/“目标未回读”。

### 5. 采集期间与回基准（rev 2）

- `keep_active()`：每 150 ms 续发；失帧、断档、掉使能、退出 ACTIVE、越界、
  回读目标不匹配任一出现立即停止续发。
- `keep_base()`：发送并确认 `goal` 后，持续续发直至参考角与实测角都返回；
  0.5 s 最低观察、3 s 超时。
- `aborted(why)` 统一判定：断档/失帧/越界/掉使能/HOLD/回基准失败时，
  `run_sweep` 与 `run_auto` 整体停下，不开始下一次运动。

### 6. HOLD 与撤销使能

`armed=1 + ACTIVE` 才发 `PB HOLD` 并等 `armed=1, bench=HOLD` 回读；
`armed=0` 判为撤销使能、不发指令；已在 HOLD 不重复发；OFF 时固件忽略
HOLD，不发指令。

## 假串口回归（`test_camera_pitch_baseline.py`，17 项）

`FakeSerial` 注入 `Link(..., ser=...)`：每 20 ms 产生一帧 22 路遥测，
参考角按 0.06°/帧逼近 goal、实测角跟随参考；支持 `manual` 帧队列、
重复帧、NaN、断档和“回基准卡住”等故障注入。

| 用例 | 覆盖点 | 结果 |
|---|---|---|
| `test_bench_command_encoding` | `PB 2000` / `PB -1500` / `PB HOLD` | OK |
| `test_trial_sends_only_pb_and_confirms` | 全程无裸命令；进入/阶跃/续发/回基准 | OK |
| `test_stale_frame_cannot_confirm_readback` | 旧 `now_ms` 帧不能确认 | OK |
| `test_target_not_read_back_stops` | 一直旧 goal → “目标未回读” | OK |
| `test_not_active_stops` | 一直不回 ACTIVE → “未进入 ACTIVE” | OK |
| `test_frame_loss_stops_resending` | 失帧 0.25 s 后中止，返回后无发送 | OK |
| `test_hold_keeps_armed_but_disarm_is_different` | HOLD 确认与断使能区分 | OK |
| `test_no_send_before_preflight_checks` | 未使能/超限/跟随中 → 零发送 | OK |
| `test_return_to_base_uses_same_checks` | 回基准途中掉使能 → 中止 | OK |
| `test_duplicate_board_time_does_not_refresh` | 重复时间不刷新、不能确认 | OK |
| `test_nan_rate_rejected` | NaN 被 `state_error` 与分帧层拒绝 | OK |
| `test_guard_boundaries_match_firmware` | 14.9 放行 / 15.0 拒绝；6.4 / 6.5 | OK |
| `test_gap_board_time_not_accepted` | 断档帧作废、清空 `last`、重新对齐 | OK |
| `test_confirmation_uses_shared_guard_boundary` | 确认帧 rate=15.0 拒绝、14.9 放行 | OK |
| `test_gap_during_active_aborts_resending` | ACTIVE 中 300 ms 断档 → 中止且不再发送 | OK |
| `test_gap_aborts_current_trial` | trial 断档后不回基准、不下一条命令 | OK |
| `test_return_to_base_requires_ref_and_pitch` | ref 卡住 → “回基准未确认（ref/pitch）” | OK |

全部使用合成帧，不访问真实串口。

## 执行的命令与结果

```text
$ python3 -m py_compile camera_pitch_tune.py test_camera_pitch_baseline.py
COMPILE_OK

$ python3 tools/pitch_tuning/test_camera_pitch_baseline.py
Ran 17 tests ... OK

$ PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tools/pitch_tuning -v
Ran 30 tests ... OK
```

合计 30 项通过（台架协议 17 + 评分 8 + 录波 5）。

## 与固件对齐的常量

- `PB ` 前缀、HOLD 语义、进入窗口 `|pitch|≤2°`、目标 `|angle|≤5°`、
  参考窗口、健康判据 `|pitch| < 6.5°`、`|rate| < 15°/s`（脚本用 `>=`
  判越界）、350 ms 无命令转 HOLD：`tests/firmware/basic/camera_pitch_gimbal`；
- 断档上限 80 ms：复用 `camera_pitch_capture.MAX_GAP_MS`；
- 续发 0.15 s、回读超时 0.5 s、新鲜度 0.25 s、回基准最低 0.5 s / 超时 3 s、
  ref/pitch 容差 0.1°/0.2°。

## 未执行 / 保持原样

- 实机操作、烧录、改保护、写增益、自动扫描：未做，继续暂停；
- 固件、PA/PS 实装值、使能条件未改动；
- 下一轮实机仍为“同一基准角、同幅度正反向基线”，等 Codex 核对台架后开始。

## 待复查

1. 断档后只恢复遥测、不恢复本次动作；操作员需重新发起下一个 trial
   （重新走完整的 ACTIVE + 目标回读），是否符合预期；
2. 回基准的 ref 容差 0.1°、pitch 容差 0.2°、最低 0.5 s / 超时 3 s 是否合适；
3. 回拨帧当前直接丢弃且不重新对齐（板端重启会导致遥测持续过期直到脚本
   重开），是否接受这种安全侧失败。