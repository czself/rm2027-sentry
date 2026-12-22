# Stage 1 / Stage 2 验证记录（2026-12-18—2026-12-22）

现场指标来源为操作者提供的该时段真机测量、逐帧阶跃追踪和 A/B 记录；本次本机复验单列在后。
**25,000 输出上限尚未刷写实测，不能沿用 22,000 上限下的性能结论。**

## Stage 1：帧率、延迟和预览

- 实测相机 **120.2 Hz**；检测延迟 **42.3 ms → 1.97..2.68 ms**，容器 CPU **234% → 123%**。
- `vision_bringup.launch.py` 移除逐帧 JPEG 的 `image_probe`；`detector_node.cpp` 对 binary/number/result 图像及绘图执行 **4:1 debug decimation**，数字诊断和检测输出保持全帧率。
- 图像订阅使用 `SensorDataQoS().keep_last(1)`，只保留最新待处理帧。
- 现场 `mjpeg_viewer.service` 已配置 **:8080 自动启动**；仓库同步单元为 `vision_ws/systemd/mjpeg_viewer.service`，使用 `myself`、Humble 和 `/home/myself/ros_ws`，跟随 `auto_aim.service` 启动。本次仅同步文件，未安装或重启服务。

## Stage 2：TF、静态锁定和 3D 几何

- `gimbal_odom → gimbal_link` 的 IMU/TF pitch 在 **28.43°** 检查点差值为 **0.00°**；Nav2 的 `odom` 严格隔离。
- 线上 pitch 为 `-INS.Pitch`；ROS 四元数使用 `setRPY(roll, -wire_pitch, yaw)`。`TransformTargetCoordinates` 使用同一四元数的逆旋转位置、速度和方向向量；**125 组**变换测试通过，串口 wire 布局未改。
- Tracker 在惯性 `gimbal_odom` 输出九状态整车 EKF，`aim_at_armor_center=false`、`lost_time_thres=0.08`；静态检测与跟踪 **240/240（100.0%）**。
- `gimbal_antispin.h` 未进入旋转态时只重建实际观测的 **i=0**，不再选择相邻的未亮装甲板。
- 已知 IMU 倾角用于 `Ry(pitch)Rx(roll)` 去倾斜、恢复水平转子相位；位置/速度预测、`r1/r2/dz` 和中心锁定都在 `gimbal_level` 完成，再逆旋转回 `gimbal_link`。Roll 与 Pitch 使用相同历史时间点，修复了旧平面模型遗漏的垂直半径分量。
- 本机 3D 回归 **36,656 次断言 / 3,250 个 3D 用例**通过，最大朝向角误差 **0.00004041°（约 0.00004°）**。现场垂直偏移 **0.057 m → 0.024 m**，后者距离标定枪管轴约 **0.3 mm**。

## 延迟标定与已实测 Yaw PID

`sentinel_config.h` 默认 **VD 24 ms**。这里补偿的是 IMU 回传、旧姿态快照及目标下发的闭环总延迟，不只是 UART 传输时间。

| 真机项目 | 旧值 / 基线 | 已验证结果 |
| --- | --- | --- |
| 120 Hz Stage-2 `Y +10`，VD 5 → 24 ms | 超调 1.57°，稳定 360 ms | 超调 **0.16°**，稳定 **240 ms** |
| `Y +10/-10/-19 --1d`，VD 5 → 24 ms | 超调 1.56..3.55°，稳定 330..420 ms | 超调 **0.15..0.19°**（降低 **8.5×..23.8×**），稳定 **209..270 ms** |
| 纯 `YG ±10`，输出上限 **22,000** | 六组 PID 现场对比 | **150 ms / 0.24°**；更高 Kp 时超调 **0.7..1.5°** |

保留现场选定的 PID：`YAW_ANGLE_KP/KI/KD = 32/0/0.95`，`YAW_SPEED_KP/KI/KD = 200/15/0`。

## 地板反射与旋转跟踪

- `detector.cpp::RemoveFloorReflections` 在分类及共享灯条去重之后，按同色、上下位置、水平偏移、尺寸比和相对置信度删除下方反射；无世界 Z 截断。`classifier_threshold=0.65`，保留独立的 `allow_blank_armor` 分支。
- 光亮地板的镜像 **“2”误检降低 99.1%：110 → 1**；复验 **15 s / 1,362 次检测**，误检占比 **0.07%**。
- Sentinel 的 `center_lock_rad_s` 已由 **6.0 → 2.5 rad/s**；进入/退出旋转阈值仍为 **1.5/1.0 rad/s**，窗口仍为 **18°**。AS1 在旋转态低于 2.5 rad/s 选板，达到 2.5 rad/s 自动中心锁定；AS2 在旋转态中心锁定。
- 现场 AS1 旋转跟踪率 **56.0% → 70.3%**，掉跟 **5 → 2**；AS2 测得 **Pitch err 0.54°、Yaw p50 0.22°、ey_mean +0.14°**。
- 两装甲板试验底盘的纸板侧面造成约 **0.81 s / 97 帧盲区**；该盲区长于 0.08 s 丢失阈值，应与可见装甲板期间的跟踪误差分开解读。

## BMI088 暖机重启

- `BMI088driver.c` 默认零偏接受阈值 **0.05 rad/s**、加速度模长峰峰值阈值 **2.0 m/s²**，均可通过 `#ifndef` 宏覆盖；移除诊断宏门控。
- 保留 **6000 次采样均值计算与扣除**、`|gNorm−9.8| ≤ 0.5` 和三轴 `gyroDiff ≤ 0.15` 检查。
- 已修复 Y 轴零偏 **−0.0266 rad/s** 时暖机重启进入 `Error_Handler`、错误码 **0x10** 的问题；现场验证 **5.8 s 热启动进入 ACTIVE**。

## 本次发布前改动与本机复验

- `YAW_SPEED_MAX_OUT`：**22,000 → 25,000**；新值 **待刷写后台架检查**，尚无新性能数据。
- `GM6020_COMMAND_LIMIT=30,000`；现有 `fminf(YAW_BASE_RATE_CURRENT_FF_MAX, GM6020_COMMAND_LIMIT - YAW_SPEED_MAX_OUT)` 自动将基座旋转 FF 余量限制在 **5,000**，合计不超过 30,000。两组 PID 增益未改。
- 同步 `mjpeg_viewer.service`，内容与提供的现场单元一致，`ExecStart` 通过 `bash -n` 语法检查。`systemd-analyze verify` 被本机沙盒 socket 权限阻止，未宣称已完成服务启动验证。

```sh
cmake --build c-board/build-host -j2
ctest --test-dir c-board/build-host --output-on-failure
cmake --build c-board/build-sentinel -j2
```

结果：**25/25 CTest 通过；Sentinel 编译/链接通过，0 warnings / 0 errors**，正式固件符号与 ELF 段检查通过。
当前 `c-board/build-sentinel/output/app.bin` 为 **123,432 字节**；构建日志为 `/tmp/rm2027-final-prep-sentinel-build.log`。
本次没有 SSH、刷写或 Git 提交；上述现场结果属于已提供的历史实测，不是新 25,000 固件的实测结果。

## 刷写后及比赛签核待办

- **25,000 输出上限：**刷写后复测 `YG ±10` / 视觉阶跃与旋转锁定，检查超调、稳定时间及 PID+FF 饱和表现；以新实测决定是否接受，不预设收益。
- 实弹测速仪测弹速，使用 `BC 1 <speed>` 标定并验证弹道补偿。
- 完成 `fire_window_ok` 发射授权门控联调与实弹验收，确认窗口外禁止出弹。
- 装回 **Mid-360 LiDAR** 后重新调校并验收 Pitch。
