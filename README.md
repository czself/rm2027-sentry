# RM2027 Sentry Full-Stack Repository (`rm2027-sentry`)

RoboMaster 2027 3V3 哨兵机器人全栈工程（4 轮 45° X 型全向轮底盘，整车约 `15.9 kg`，云台倒装 Livox Mid-360 3D 激光雷达）。

## 仓库结构

- `c-board/` — STM32F407（RoboMaster 开发板 C 型）FreeRTOS 嵌入式电控固件
  - 全向轮底盘逆解与小陀螺控制（支持导航速度指令在云台系下解耦并叠加底盘小陀螺）
  - 双轴云台串级控制、BMI088 陀螺仪、视觉串口协议与裁判系统解析
  - Host 单元测试与标定/调参工具脚本
- `nav2027_real/` *(待小电脑 `10.101.4.69` 上线后同步提交)* — ROS 2 Humble 上位机 3D 定位与边转边导航栈
  - `Point-LIO + small_gicp_relocalization` 3D 重定位 + 全局自动初始化（`auto_init_pose_3d.py`）
  - Nav2（`pb_omni_pid_pursuit_controller` + `spin_cmd_mixer` + `velocity_smoother` + `collision_monitor`）
  - 真机实测边转边导航（`wz = 3.4 rad/s`）、防撞安全圈与 RMUL 2027 半场战斗区地图

## 快速编译（C-Board）

```bash
cd c-board
./scripts/build.sh
```
