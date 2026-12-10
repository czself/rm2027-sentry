# 相机云台 Pitch 视觉输入

上位机只识别纸质 ArUco 标记 `DICT_4X4_50 / ID 17`。同一帧只出现一个匹配标记时，计算标记中心相对相机主点的俯仰角误差并送到独立的相机云台固件。默认只在终端报告识别结果，加 `--preview` 可观察带标记框的图像。

需要带 `aruco` 模块的 Python OpenCV。使用串口时还需安装 `pyserial`。Hik 相机可在现有 ROS 2 环境下通过 `sensor_msgs/Image` 和 `cv_bridge` 接入。普通 USB 相机可直接通过 V4L2 接入。

```bash
python3 tools/camera_pitch_gimbal/marker_observer.py --write-marker /tmp/pitch_marker.png
python3 tools/camera_pitch_gimbal/marker_observer.py --camera 0 --preview
python3 tools/camera_pitch_gimbal/marker_observer.py --ros-topic /image_raw
```

打印时保留标记四周白边。Hik 相机的订阅程序应运行在与相机节点通信的 ROS 环境中，使用相同的域设置。在独立相机云台已连接的情况下，用下面的形式发送串口数据，将 `$CAMERA_FY` 和 `$CAMERA_CY` 换成对应图像分辨率的标定值（单位为像素）。图像边缘畸变明显时，使用去畸变图像及其内参。

```bash
python3 tools/camera_pitch_gimbal/marker_observer.py --ros-topic /image_raw \
  --serial /dev/ttyUSB0 --fy "$CAMERA_FY" --cy "$CAMERA_CY"
```

`--serial` 对应 C 板 USART1，921600 8N1。帧包含 `CP` 字头、16 位序号、16 位有符号垂直角误差（千分之一度，向下为正）和校验值。整数均为小端，校验采用前 6 字节的 CRC-16/CCITT-FALSE。无唯一标记、角误差超出 ±20° 或 ROS 帧超过 150 ms 时停止发送，由固件处理观测超时。
