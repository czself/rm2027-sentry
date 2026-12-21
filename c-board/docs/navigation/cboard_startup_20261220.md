# C 板上电校准超时与串口恢复记录

2026 年 12 月 20 日，哨兵实机，本机 Horco CMSIS-DAP 与小主机 CH340 联查。

**现场重新上电后，C 板与小主机双向通信恢复。** 本次 BMI088 校准通过，`ins_sensor_init_error=0x00`、`ins_init_status=2`（READY）、`g_robot.initialized=1`。在 10.02 秒内，串口进程 3348 读取 11,022 字节，小主机收到 501 帧 `/nav_active=False`，约 50 Hz。此时底盘没有接管导航。

此前两次启动的 BMI088 在线校准均超时，FreeRTOS 控制任务未启动。虽然 DMA 收到了下行报文，但 C 板没有发送状态帧。旧状态是完全没有 `/nav_active` 样本。现已验证双向串口可用，仍需排查偶发校准失败。

同期的定位和规划结果见[场地实测记录](arena_nav_20261220.md)。

## 板上程序

使用 OpenOCD 的 SWD 内存访问接口读取运行中的板子。读取时未连接 GDB、未暂停 CPU，未改动 Flash。初次取证后，经现场确认急停和发射机构隔离，仅进行了 **一次** 系统复位，未重新烧录。

| 核对项 | 实测 |
| --- | --- |
| 探针与芯片 | Horco CMSIS-DAP v2，SWD DPIDR `0x2ba01477`，DBGMCU IDCODE `0x101f6413` |
| 固件 | `c-board/build-sentinel/output/app.bin`，构建产物修改时间 2026-12-18 19:14:39，Debug，`ROBOT_PROFILE_SENTINEL=1` |
| 取样范围 | 读取自 `0x08000000` 的 128 KiB。前 123,208 字节与上面 bin 逐字节相同，后面 7,864 字节全为 `0xff` |
| 应用区 SHA-256 | `39affe959179ba27c38c7923363aaec2f5ff47500a92dac5f796179a035ce8ea` |
| 入口向量 | 初始栈顶 `0x20020000`，复位向量 `0x0801a7a5`，与同目录 ELF 一致 |
| 其他产物 | 普通 `build/output/app.bin`、`test_uart2_tx.bin` 和 `test_uart2_rtos.bin` 均不匹配 |

这是对构建产物的识别。源码工作区有未提交改动，不能据此断言与某个 Git 提交完全相同。

## 前两次启动失败记录

下列 RAM 地址只适用于上述 ELF。其他构建应重新从符号表解析地址。板上计时单位为毫秒。

| 变量或观测项 | 地址 | 复位前 | 复位后 |
| --- | --- | --- | --- |
| DWT 采样 PC | `0xe000101c` | 多次 `0x08002a0e` | 校准中有变化，最后固定在 `0x08002a0e` |
| `uwTick` | `0x20009ef4` | 17,007 | 回到 394，经过 10,743、13,872、17,002，最后停在 17,006 |
| `xTickCount` | `0x20009934` | 0 | 0 |
| `ins_sensor_init_error` | `0x20004d54` | `0x10` | 从 0 变为 `0x10` |
| `ins_init_status` | `0x20004d55` | 4 | 从 1 变为 4 |
| `g_robot.initialized` | `0x20004121` | 0 | 0 |
| `link_stats` 中接收、发送和导航帧数 | `0x20006c48` 起 | 全部 0 | 全部 0 |

两次读取的 SEGGER RTT 日志完全相同。以下摘录去掉了终端颜色码。

```text
I:[bsp_can] CAN service initialized
W:[bmi088] calibration interrupted; waiting for stillness
E:[BMI088] calibration timed out; offline parameters loaded
```

## 报错如何传到导航

1. [机器人配置](../../applications/robot/config/robot_config.h#L167) 定义 2 秒启动等待和 15 秒 IMU 初始化预算，与约 17 秒的停机时刻吻合。
2. [BMI088 校准](../../components/devices/imu/bmi088/BMI088driver.c#L179) 要求完成 6,000 个样本的稳定窗口。加速度模长峰峰值超过 0.5 m/s²，或任一轴角速度峰峰值超过 0.15 rad/s，会中断本轮。完整窗口还要检查重力模长均值和陀螺零偏。记录只说明至少有一轮被打断，不能由此确定振动来源、哪个轴超限或传感器损坏。
3. [超时处理](../../components/devices/imu/bmi088/BMI088driver.c#L306) 在加载离线参数后仍返回失败。[错误码](../../components/devices/imu/bmi088/BMI088driver.h#L96) `0x10` 是 `BMI088_CALIBRATION_ERROR`。[INS 初始化](../../components/devices/imu/ins/ins_task.c#L183) 记录 `INS_INIT_SENSOR_ERROR` 并返回空指针。
4. [云台初始化](../../applications/robot/gimbal/gimbal.c#L554) 和 [整机初始化](../../applications/robot/robot_app.c#L97) 随之失败，[固件入口](../../firmware/rm_f407/robot_firmware.c#L27) 停在创建任务之前。[主程序](../../firmware/rm_f407/main.c#L123) 转入 [Error_Handler](../../firmware/rm_f407/main.c#L221)，关中断并循环，与实读 PC 及系统计时相符。
5. [控制任务](../../applications/robot/robot_app.c#L143) 未运行，缺少 `0x5A` 回传，无法从 bit5 得知 C 板接管状态。

## 为什么收到字节，应用计数仍为零

[串口初始化](../../platform/boards/rm_f407/generated/usart.c#L138) 配置 USART1 的 PB7 接收、PA9 发送。固件在 [Gimbal_Init 返回后仍然注册串口](../../applications/robot/robot_app.c#L72)，随后才汇总各模块结果。注册会[立即启动接收 DMA](../../platform/stm32f4/usart/bsp_usart.c#L68)。此时即使软件已经关中断，普通模式 DMA 仍可完成这次搬运。

本次复位后两次只读取样相同。ELF 中 `huart1.pRxBuffPtr` 与 `usart_rx_inboxes[1].dma_buffer` 均指向 `0x20008b3c`，传输长度为 52 字节。DMA2 Stream5 的源地址为 `0x40011004`，目的地址也是 `0x20008b3c`，剩余计数为 0。按接收顺序分帧如下。

```text
a6 10 01 00 73 90 00 00 00 00 00 00 00 00 00 00 00 00 68 17
a6 10 01 00 74 90 00 00 00 00 00 00 00 00 00 00 00 00 ef 67
a6 10 01 00 75 90 00 00 00 00 00 00
```

本机编译[项目原有解码器](../../components/devices/vision/vision_protocol.c#L257) 离线验证。前两帧的 `seq` 分别为 36979、36980，长度和 CRC 均通过，`flags=0x0001`，三个速度分量全为零。翻转一个数据位后两帧均被拒绝。余下 12 字节包含序号 36981，只算片段。ENABLE 位代表上位机的请求，不能代表 C 板已经接管。

固件使用[延迟分发模式](../../firmware/rm_f407/robot_firmware.c#L19)，需要串口中断入队，再由 [RobotMotorTask](../../firmware/rm_f407/freertos/robot_tasks.c#L214) 分发。此次 `rx_event_count`、`dispatched_event_count`、`link_stats.nav_frames` 均为 0，DMA2 Stream7 发送源、目的地址和 `tx_frames` 也为 0。结果说明下行字节到达过板上，无法证明持续收包或上行线的好坏。

## 串口交叉验证

- 小主机上 `rm_serial_driver` 独占 `/dev/ttyUSB0`，921600、8N1、无流控。它按 50 Hz 尝试发导航帧，观测到的下发速度为零。
- 经确认重启一次 `auto_aim.service` 后，进程从 3322 变为 8291。重启前后分别采样 10 秒，两次进程的读取字节增量都为 0。随后连续 240 秒、跨 C 板复位另测 45 秒，均无 `/nav_active` 样本。
- 再次同步复查 12 秒，串口进程 `rchar` 始终为 73699，`syscr` 始终为 99。ROS 能发现发布者，仍收到 0 帧。DAP 同时两次读到 `uwTick=17006`、`xTickCount=0`、`PC=0x08002a0e`。
- 小主机上次开机的进程 3391 记录过 `NAV_ACTIVE disabled`。仓库既有 12 月 15 日联调记录也曾显示 50 Hz 回传。历史互通不能替代本次双向验收。
- 日志目录在小主机 `~/nav2027_real/log/navfix_20261220_1430/`，参见 `serial_delta.log`、`serial_delta_after.log`、`monitor_rx.log` 与 `board_reset_rx.log`。

## 现场重新上电后的实测

本次由现场人员重启。DAP 只读检查显示，程序计数器持续变化，RTOS 计时推进。连续两次读取相隔约 1.02 秒，`nav_frames` 从 3709 增至 3759，`tx_frames` 从 4318 增至 4369，CRC 错误、格式错误、发送丢弃和导航非有限值计数均为 0。串口回传记录见小主机同目录的 `rx_reboot1.log` 和 `rx_reboot_30s.log`。

| 通过校准时保留的值 | 读数 | 固件验收条件 |
| --- | --- | --- |
| 校准温度 | 35.75 °C | 记录值 |
| 重力模长均值 | 9.77849 m/s² | 9.8 ± 0.5 m/s² |
| 三轴陀螺零偏 | +0.002079、+0.000285、−0.001651 rad/s | 各轴绝对值不超过 0.01 rad/s |
| 加速度比例因子 | 1.00322 | 与 9.81 除以重力模长均值相符 |

本次通过时三个轴的零偏均有余量。前两次的中断警告只能由加速度模长或角速度峰峰值超限触发。它不能说明后续每次重试都失败在同一条件。故障没有指向固定的串口断线，间歇性振动、测量噪声及供电变化仍未区分。

## 后续判据

传感器初始化已通过加速度计与陀螺仪的寄存器检查，随后才进入校准。对照本次 ELF 的指令和栈布局，退出后残留的三轴角速度峰峰值约为 0.0362、0.0501、0.0320 rad/s，与相邻最大值减最小值分别相符。这仅是末段数据，不能复原触发警告时的完整窗口。源码中临时诊断宏的历史台架数值也不能充当本次测量值。

先保留初始化保护。下一次可记录每个校准窗口的采样数、加速度模长峰峰值、三轴角速度峰峰值与均值、被拒原因，分清有效振动、噪声和零偏。当前日志没有这些数值。若做诊断固件，需保留失败时的安全停机路径，单独确认后再刷写。

恢复通信应同时看到 `INS_INIT_READY`、`g_robot.initialized=1`、系统和 RTOS 计时持续推进、板上 `nav_frames` 和 `tx_frames` 持续增加、小主机收到持续的 `/nav_active`。急停状态能收到 `False` 就能验证回传，不需要为测试通信启用底盘。
