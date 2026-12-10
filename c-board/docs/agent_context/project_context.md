---
type: project_context
status: active
updated_by: planner
---

# 独立相机云台 Pitch 台架

Codex 负责试验设计、决定和复查。Claude Code 负责代码、重复检查和实现记录。当前范围是独立相机云台的 Pitch 角度环。

- 固件在 `tests/firmware/basic/camera_pitch_gimbal/`，测试工具在 `tools/pitch_tuning/`。
- 板端使用 C 与 CMake，上位机工具使用 Python。
- 当前读取到 `PA 15 0 0.15`、`PS 10 12 0`。这些是固件配置的起始值，暂无有效阶跃或辨识报告支持它们是实测最优值。

下一次交接以 [当前任务](tasks/pitch-angle-baseline/plan.md) 为准。
