# 板载 USART2 接口双向测试

测试 C 板丝印 USART2 的四针接口，实际 MCU 外设为 **USART1 / huart1**。
两个独立固件都不启动机器人应用、CAN 或电机。默认的 `test_uart2_tx` 使用裸机循环。
周期发送直接调用 HAL。接收使用 BSP 的 DMA 空闲检测和延后分发，主循环通过
`USARTSend` 回复收到的文本。

## 接线与串口设置

- 板端 TX（PA9）接 USB-TTL 的 RX。
- 板端 GND 接 USB-TTL 的 GND。
- 板端 RX（PB7）接 USB-TTL 的 TX。
- 使用 3.3V TTL 电平，不连接接口电源脚。
- 串口助手设置 **921600 baud、8N1、无流控、文本接收**。

## 电脑发给 C 板

在串口助手中发送 `hello`，末尾添加 CR、LF 或 CRLF。每行支持 1 到 96 个可打印
ASCII 字符。板端返回类似 `[UART2_ACK] rx=1 errors=0 data=hello` 的应答，
其中 `rx` 为收到的有效行数。空行、超长行和含非打印字符的行会被忽略。

关闭串口助手后，可在仓库根目录用已安装 pyserial 的 Python 运行自动检查。

```bash
python3 c-board/tests/firmware/basic/uart2_tx_test/check_rx.py /dev/ttyUSB0
```

脚本会先等待诊断固件的文本标识，再发送 100 行随机文本。它只适用于这里的两种诊断固件。

## FreeRTOS 诊断版

在同一个构建目录中选择 `test_uart2_rtos` 可以单独生成带姿态输出的诊断固件。
它使用板载 BMI088，每 1 ms 更新姿态，每 5 ms 在串口任务中分发接收数据，
每 20 ms 使用 DMA 发送一行 `[UART2_RTOS]`。初始化期间需等待传感器校准。
串口任务使用相同的文本应答格式，串口助手发送一行后可看到对应的编号和原文。

`valid=1` 时，`ypr_mdeg` 依次为偏航、俯仰、横滚，单位为千分之一度。
`valid=0` 表示姿态不可用，此时三个零值只是占位，仍可测试串口应答。
`err` 记录 UART 错误和接收恢复失败，`lost` 记录接收队列覆盖或拒收，
`drops` 记录发送未成功提交的次数。自动检查要求姿态有效且状态行序号连续。

## 构建与烧录

在仓库根目录执行：

```bash
cmake -S c-board -B c-board/build-uart2-tx -DCMAKE_BUILD_TYPE=Debug
cmake --build c-board/build-uart2-tx --target test_uart2_tx --parallel 2
```

产物位于 `c-board/build-uart2-tx/output/test_uart2_tx.{elf,hex,bin}`。
连接调试器后，需要实际替换板上固件时再执行：

```bash
cmake --build c-board/build-uart2-tx --target flash-test_uart2_tx
```

## 预期输出与判定

每 500ms 一行，阻塞/DMA 交替，序号递增：

```text
[UART2_TX] mcu=USART1 baud=921600 mode=BLOCKING seq=0 ... pattern=0123456789ABCDEF
[UART2_TX] mcu=USART1 baud=921600 mode=DMA seq=1 ... pattern=0123456789ABCDEF
[UART2_TX] mcu=USART1 baud=921600 mode=BLOCKING seq=2 ... pattern=0123456789ABCDEF
```

- 两种模式均持续输出、序号连续、固定 pattern 正确，说明本测试条件下发送正常。
- `block_ok` 与 `dma_done` 持续递增，`err`、`timeout` 应为 0。
  计数在组帧时采样，因此本行尚不包含本次发送结果。
- 阻塞正常、DMA 缺失或仅输出一次：检查 DMA2 Stream7/Channel4、DMA2 Stream7 IRQ
  以及 USART1 IRQ。DMA 完成后还需要 USART TC 中断结束发送状态。
- 完全无输出：核对接口、共地、TX/RX交叉、波特率、供电及固件是否运行。
- 乱码：先检查波特率、电平和时钟。

无输出时可通过 GDB 查看 `g_uart2_tx_stats`，包括发送成功数、DMA完成数、忙次数、
错误数、DMA超时数及最近 HAL 状态/错误码。发送成功只代表 MCU 已执行发送，
仍需在外部串口接收端看到数据才能确认物理链路。

发送缓冲区在 DMA 完成前不改写；DMA超过100ms未完成时中止发送并计数，
便于发现完成中断缺失。若中止失败则进入 `Error_Handler`。

## 2026-12-15 实板验证

使用 Horco CMSIS-DAP（`faed:4870`）烧录，OpenOCD报告 STM32F407、
1024KiB Flash，编程后 `Verified OK`。CH340（`1a86:7523`，`/dev/ttyUSB0`）
以921600 8N1采集16秒，共4080字节、32帧，序号20–51连续，BLOCKING/DMA
各16帧，固定pattern全部正确，`err=0`、`timeout=0`，DMA完成计数持续增加。
结论：该次接线下，板载USART2接口的USART1阻塞及DMA发送均通过。

原1MiB Flash已备份，固件和原始接收数据放在被Git忽略的本地目录：

- `c-board/build-uart2-tx/output/test_uart2_tx.{elf,hex,bin}`
- `c-board/build-uart2-tx/evidence/before-uart2-tx.bin`
- `c-board/build-uart2-tx/evidence/rm2027-uart2-capture.{bin,json}`
- `c-board/build-uart2-tx/evidence/rm2027_uart2_capture.py`

构建实际使用 `/tmp/rm2027-uart2-tx-build`，产物复制到上述目录；
若需重新构建/使用flash目标，先执行前述CMake配置命令。
烧录命令的60秒外层超时最终返回124：完整Flash备份耗时70.5秒，
该次输出仍确认编程、校验、复位完成；其后外部串口采集退出0并通过数据校验。
之后烧录双向版，OpenOCD 校验通过并退出 0。先收到 3 条手动探测应答，
再逐条发送 100 条随机文本，其中 10 条分两次写入。100 条应答内容全部匹配，
接收编号 4 到 103 连续，UART 错误计数为 0，期间另收到 10 条周期输出。
详细记录见 `c-board/build-uart2-tx/evidence/uart2-roundtrip.log`。
板上保留双向测试固件，未恢复原应用。测试仅覆盖串口文本收发。
