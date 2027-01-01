# FS-iA10B 遥控接收测试 · RoboMaster C 型开发板

用这份独立的 PlatformIO 工程检查遥控器、接收机和 C 板之间的 S.BUS 链路。固件显示 CH1 到 CH10 的原始值，不启动 CAN、电机或 PWM，也不接受串口控制命令。它不改变整车工程的遥控配置。

## 接线和设置

断电接线。接收机选绿色 SERVO 标记对应的独立三针。SENS 用于传感器，CH1 至 CH10 是单路输出。

| 接收机或调试线 | C 板接口 | 用途 |
| --- | --- | --- |
| SERVO 信号 S | DBUS C8 | 板载反相电路接 PC11，USART3 接收，100000 8E2 |
| SERVO 正极 + | DBUS B8 | 5 V，需给 C 板接主电源，仅插 USB 时 B8 无供电 |
| SERVO 负极 − | DBUS A8 | GND |
| USB 转串口 RX | 板标 UART1 的 TX，PG14 | USART6 文本输出，115200 8N1 |
| USB 转串口 GND | 板标 UART1 的 GND | 共地 |

以富斯 FS-i6S 为例，确认接收机指示灯常亮后，进入「系统 → 输出模式」，在 Serial 栏选 S.BUS。主屏右滑观察通道条。可对照[富斯输出模式说明](https://www.flyskytech.com/u_file/photo/20250403/FS-i6S%20User%20manual%2020250403-CN.pdf#page=20)和[大疆 C 板 DBUS 针脚图](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=15)。

## 编译和查看通道

在本目录执行以下命令。编译产物位于 `.pio/build/c_board/firmware.bin`。烧录会覆盖板上原程序，先保留可恢复的原固件。

```sh
pio run -e c_board
# 需要把测试固件写入 C 板时，连接 CMSIS-DAP 后执行
pio run -e c_board -t upload
pio device list
```

将以下示例中的端口替换为实际连接到板标 UART1 的串口。

```sh
pio device monitor -p /dev/ttyACM0 -b 115200
```

正常时每秒输出约 10 行，每行最后十个数依次对应 CH1 至 CH10。也可通过 SWD 观察 `sbus.frames` 和 `sbus.ch[0]` 至 `sbus.ch[9]`。

```text
SBUS OK n=16053 rx=401329 err=0 bad=0 lost=0 flags=00 CH1-10=1024,1024,1024,1036,1024,240,240,240,240,1024
```

- `n` 为完整帧计数，`rx` 为接收字节数。推一个摇杆，检查对应数值是否变化。
- `err`、`bad`、`lost` 分别记录串口错误、异常帧尾和接收机报告的丢帧。计数从上电开始累计。
- `WAIT` 表示还没收到完整帧，`STALE` 表示超过 100 ms 没有新帧。`LOST` 和 `FAILSAFE` 取自接收机状态位。非 `OK` 时界面可能显示旧值。

## 摇杆实测

串口采样数据见 [records/sticks.csv](records/sticks.csv)。64.9 秒内帧计数增加 8429，约 130 帧/秒。err、bad、lost 均为 0。下表为本次采样范围，不能直接用作机械端点标定。

| 通道 | 模式 2 对应操作 | 松手读数 | 观察范围 |
| --- | --- | --- | --- |
| CH1 | 右杆左右 | 1024 | 240 至 1724 |
| CH2 | 右杆上下 | 1024 | 240 至 1710 |
| CH3 | 左杆上下 | 1024 | 428 至 1719 |
| CH4 | 左杆左右 | 1036 | 253 至 1805 |

## 顶部拨杆

这台遥控器的 CH5 保留给飞行模式。按 SwA、SwB、SwC、SwD 依次拨动时，C 板读到以下通道变化。[实板记录](records/switches.csv) 包含 522 次 SWD 采样，65.533 秒内帧计数增加 8510，约 129.9 帧/秒。串口错误、异常帧尾、接收机报告的丢帧计数均为 0。板标 UART1 也读到了相同的回拨后数值。

| 拨杆 | 辅助通道 | 实测稳定读数 | 调试变量 |
| --- | --- | --- | --- |
| SwA | CH6 | 240、1807 | `sbus.ch[5]` |
| SwB | CH7 | 240、1024、1807 | `sbus.ch[6]` |
| SwC | CH8 | 240、1024、1807 | `sbus.ch[7]` |
| SwD | CH9 | 240、1807 | `sbus.ch[8]` |

SwD 回拨时只有一个采样点为 1024，随后回到 240。CH5 和 CH10 在本次采样中保持 1024。

进入「功能 → 辅助通道 / Aux. channels」，点右箭头选 CH6，点来源名称左侧的图标选「开关」，再点名称选 SwA。先拨动 SwA 核对第六个数，再设置其余三路。若某个通道已有用途，可选其他空闲通道。主屏右滑可检查通道条，上下滑可查看更多通道。[富斯说明书第 6.8 节](https://www.flyskytech.com/u_file/photo/20250403/FS-i6S%20User%20manual%2020250403-CN.pdf#page=17)
