---
task_id: pitch-angle-bench-protocol
type: plan
status: ready_for_implementation
from: codex
to: claude
revision: 0
requires_review: true
---

# 独立相机云台角度环基线指令核对

## 实测和决定

两侧实测机械止挡约为 −31.0° 和 +26.7°。最新只读录波 `/tmp/rm2027-camera-pitch-pa-preflight-1120.csv` 为 +26.6°、未使能、输出为 0，确认 PA 15/0/0.15 和 PS 10/12/0。保持当前实装增益和固件使能条件。角度环的下一次实机任务是同一基准角、同幅度的双向基线。

## 本轮实现

当前固件 `tests/firmware/basic/camera_pitch_gimbal/main.c` 的台架指令要求 `PB ` 前缀。请在 `tools/pitch_tuning/camera_pitch_tune.py` 中统一阶跃、重复发送和 HOLD 的编码，消除裸命令。修改范围为上位机基线路径和对应的假串口回归。

- 第一次发送前核对新鲜有效的 22 路遥测、使能、跟随状态和初始角。先验证目标范围，再发送。
- 收到板端 ACTIVE 与匹配目标的较新回读后才记录成功；回读缺失、掉使能、退出 ACTIVE、姿态或角速度越界时立即停止续发。回基准也使用相同检查。
- 用假串口覆盖正确编码、旧帧不能确认、目标未回读、失帧即停止续发。HOLD 与撤销使能采用不同含义。

本轮只做离线代码和测试，禁止访问板子、烧录、变更保护、写入增益或启动自动扫描。请在此目录写 `summary.md` 并回复测试结果，等 Codex 复查。
