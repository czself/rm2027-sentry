# 2026-11-16：VOFA Pitch 遥测导致遥控失效

## 现象与对照

- 工作区修改版启用 Pitch VOFA 遥测后，底盘和云台无法响应遥控。
- 同一套设备烧入 GitHub 原版 `350d1a7bde459ff9f1e46cf21012a20708aec750`
  后，用户确认遥控正常。
- 烧回修改版后，12 秒串口采集仅得到两个完整 54 通道帧，系统时间均为
  `5669 ms`。在线、SA、ACTIVE 等数值只是故障前的短暂快照，不能证明任务持续正常。

## 根因证据

`firmware/rm_f407/freertos/robot_tasks.c` 为 `tuning_uart` 分配
`256 words = 1024 bytes`。Pitch 遥测新增运行参数、遥控状态及多个嵌套快照，
当前 ARM 编译产物中，下列同时存在的调用帧已达 1208 字节：

| 函数 | 局部变量与保存寄存器占用 |
| --- | ---: |
| `TuningTelemetry_Publish` | 272 B |
| `TuningTelemetry_GetPitchTuningChannels` | 240 B |
| `GetGimbalAxisChannels` | 344 B |
| `Gimbal_GetTuningSnapshot` | 352 B |

此数值尚未包含外层任务、其他辅助函数和上下文保存。

实板在 `vApplicationStackOverflowHook` 的硬件断点停止：

```text
halted due to breakpoint, current mode: Handler PendSV
pc = 0x08016f3a  (vApplicationStackOverflowHook)
r0 = 0x20003628  (tuning_telemetry_task_tcb)
r1 = 0x2000365c  (TCB 中的任务名指针)
```

上述地址对应修复前镜像。遥测栈底 `0x20000628` 的 FreeRTOS `0xa5` 哨兵被覆盖，
相邻 `task_runtime` 区也出现浮点/指针数据。栈溢出钩子关闭任务可用中断并循环等待，
因此遥控处理与电机任务无法正常继续，看门狗随后可复位系统。

## 修复与验证

只将遥测任务栈从 256 增至 `768 words = 3072 bytes`，保留当前 Pitch 在线调参、
54 通道顺序及安全门行为。

- `cmake --build build_sentinel --target app.elf -j2` 成功；符号与 ELF 段审计通过。
- OpenOCD 烧录及 `108504 bytes` 校验成功。
- 修复后 12 秒采集得到约 600 个完整帧，系统时间持续增长，未发现时间回退。
- 后续 SWD 读取：`unhealthy_mask=0`，六个任务计数持续增加；遥测任务已运行
  2001 次，栈最低余量 `420 words = 1680 bytes`，栈底哨兵保持 `0xa5a5a5a5`。
- 用户确认修复版的底盘和云台均恢复遥控响应。

增加遥测字段或嵌套快照时，需要重新检查调用链栈占用与实板最低栈余量。
构建成功、串口出现数据或单帧 ACTIVE 状态均不能替代持续运行检查。
