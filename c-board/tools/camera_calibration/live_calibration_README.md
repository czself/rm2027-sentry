# 海康实时内参标定

`live_calibration.py` 订阅现有 `ros2_hik_camera` 的原始 `/image_raw`。
该节点通过 MVS SDK 取流和转换 RGB8；标定器不重复打开相机。
当前实体板为普通棋盘：9×6 **内角点**、19 mm 方格。它不是 ChArUco 板。

在视觉小主机的 NoMachine 终端运行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
PYTHONNOUSERSITE=1 /usr/bin/python3 live_calibration.py \
  --output ~/calib_sessions \
  --baseline ~/ros_ws/src/rm_vision/rm_vision_bringup/config/camera_info.yaml
```

使用系统 OpenCV 4.5.4、NumPy、PyYAML、Tkinter 和 Pillow。
`PYTHONNOUSERSITE=1` 避免用户目录 NumPy 与系统 OpenCV ABI 冲突。
如订阅可发现但不收图，本次现场通过仅对查看器设置 UDPv4 的
`FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/shaobing-udp.xml` 恢复收图。

自动采样只保存完整54角点、棋盘区域锐度≥80、内角点四边形面积≥2.5%、
与既有采样归一化顶点RMS差≥0.045的图像；采样间隔至少1秒，最多50张。
这些阈值是初始工程配置，需要结合实际成像检查。签名包含位置、尺度、
旋转与透视变化，但不能代替人工确认上下、左右倾斜充分。
移动棋盘后停稳，覆盖画面九宫格、远近和倾斜方向，避免塑封反光和板面弯曲。

窗口底部：暂停/继续、计算参数、关闭。至少15张可计算，建议25～40张。
每次启动新建目录，保存原始PNG、板规格、角点观测和最终结果，不覆盖旧会话。
`camera_info.yaml` 包含 K、D、原始相机投影矩阵；未自动替换在线配置。
`report.json` 记录逐图RMS/最大误差、总RMS、覆盖网格、旧内参比较。
每第五张预留，先用其余图片拟合并评估预留图像，随后全量拟合最终参数。
预留图仅拟合外部姿态，没有参与该次K/D拟合；它仍不是独立测距真值验收。

低重投影误差并不独自证明标定成功：检查空间覆盖、倾斜多样性、打印比例、
与实际使用分辨率/ROI一致，并用独立目标做距离验证。
显示 CANDIDATE 只表示满足工程初筛条件，不表示实车精度已验收。

2026-11-04 现场：MVS原始流1440×1080与NoMachine窗口截图已确认；
合成54角点检测通过，已知K/D生成的30姿态带0.1px噪声测试得到
拟合RMS 0.138px、预留RMS 0.140px，YAML输出通过。这是合成测试，
不是当前相机的标定成绩。实际图片采样与标定仍待完成。
标定临时曝光由5000us改为20000us，增益保持6；在线识别配置文件未更改。
