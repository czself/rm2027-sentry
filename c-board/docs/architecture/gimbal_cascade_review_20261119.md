# 当前电机串级控制与视觉外环审查

日期：2026-11-19。范围为当前工作区源码；编译默认增益与在线修改后的 RAM 增益需分别看待。

## 结论

视觉外环应位于角度环上层，其输出进入角度环的参考输入；角度环输出角速度参考，
速度环输出电调控制给定。当前工程已有这个信号层级，但视觉部分是几何解算、
参考锁存和限速，没有独立的视觉 PID。相机重新观测执行结果，构成视觉外反馈。
三个层级不要求都采用完整 PID。

```mermaid
flowchart LR
    V[相机 / 检测 / 跟踪] --> R[视觉误差与角度参考生成]
    R -->|目标角度| A[角度控制器]
    A -->|目标角速度| S[速度控制器]
    S --> U[叠加前馈 / 方向处理 / 限幅]
    U --> M[电调 / 电机 / 云台]
    M --> I[IMU]
    I -->|角度反馈| A
    I -->|角速度反馈| S
    M -->|下一帧图像| V
```

## 现有电机拓扑

| 执行器 | 当前 C 板控制链 | 反馈 |
| --- | --- | --- |
| Pitch GM6020 | 参考角 → 角度 PD → 速度 PI → 电调给定 | IMU Pitch；GyroX 转 deg/s |
| Yaw GM6020，自动跟随/角度保持 | 参考角 → 角度 PID → 速度 PID → 电调给定 | IMU 累计 Yaw；GyroZ 转 deg/s |
| Yaw 手动活动/制动 | 速度目标/零速度 → 速度 PID → 电调给定 | IMU GyroZ |
| 底盘 M3508 | 轮速参考 → 速度 PID → C 板电流 PID → 电调给定 | 编码器转速 rad/s；电调转矩电流反馈 |
| 摩擦轮 M3508 | 轮速参考 → 速度 PID → 电调给定 | 编码器转速 rad/s |
| 供料 M2006，单发 | 累计编码器角目标 → 角度 PID → 速度 PID → 电调给定 | 电机编码器角与转速 deg/s |
| 供料 M2006，连发 | 速度目标 → 速度 PID → 电调给定 | 编码器转速 deg/s |

底盘跟随云台时，车体相对 Yaw 误差还会在应用层生成底盘旋转速度，再经过运动学
解算分配轮速；该层与云台自身的视觉、姿态闭环不同。

源码入口：

- `applications/robot/robot_app.c`：控制任务形成各模块命令，电机任务先更新 IMU 反馈再运行电机闭环。
- `applications/robot/gimbal/gimbal.c`：参考生成、视觉门控、前馈与云台配置。
- `components/devices/motor/dji/dji_motor.c`：按使能位依次计算角度、速度、电流控制器。
- `applications/robot/chassis/chassis.c`、`applications/robot/deliver/deliver.c`：其他电机环路配置。

## Pitch 的实际执行过程

1. INS 任务每 1 ms 更新姿态。电机任务每 5 ms 读取最新快照，更新 IMU Pitch 和
   GyroX（rad/s 转 deg/s）的反馈缓存。
2. 应用任务每 20 ms 执行 `Gimbal_Update()`。自动跟随需处于对应模式、Yaw 为 ANGLE、
   视觉目标在线且 TRACKING、数值有效；哨兵 profile 还需通过目标策略。
3. 每个新 `target.seq` 只解算一次视觉角度。Pitch 的几何修正量为：

   `e_vis = -atan2(z, sqrt(x*x + y*y)) * 180/pi`

   `theta_goal = imu_pitch_at_processing + e_vis + pitch_trim`

   上位机下发的 `x/y/z` 是云台坐标系中的位置。`target.yaw` 是目标状态中的姿态量，
   当前云台控制没有直接拿它当云台 Yaw 参考。
4. 对锁存的 `theta_goal` 进行参考推进限速、Pitch 软限位，得到 `pitch_hold_ref`。
5. `PublishPitchCommand(ANGLE_LOOP, ...)` 发布命令。随后每 5 ms 的
   `DJIMotorControl()` 计算角度误差，角度控制器输出 `omega_ref`；速度控制器比较
   `omega_ref` 与 IMU 角速度，输出电调给定。
6. 重力前馈在速度控制器之后叠加，随后处理电机安装反向、型号限幅并发送 CAN。
   Pitch 的配置只使能 `ANGLE_LOOP | SPEED_LOOP`，未使能 C 板 `CURRENT_LOOP`。

角度环和速度环都在 200 Hz 任务里计算；50 Hz 是应用参考生成周期，不是角度环周期。
视觉测量的刷新率由相机/跟踪器决定，读取同一缓存 50 次不等于获得 50 帧新图像。

编译默认值是角度环 `100/0/0.5`、速度环 `10/15/0`；角度输出限幅 5000 deg/s，
速度输出限幅 15000，速度积分限幅 5000，重力前馈系数为 0。

## 本次发现的结构与语义问题

### 1. PG 台架参考能覆盖视觉，注释存在冲突

`gimbal.c` 的视觉分支先写 `pitch_hold_ref`。后续代码只要
`Gimbal_GetBenchPitchReference()` 返回有效，就再次用 PG 参考覆盖它，未以
`vision_held` 阻止覆盖。旧注释和头文件仍写“视觉优先”。

因此，PG 有效时，视觉接管标志与实际执行的 Pitch 参考来源可能不一致。PG 由
PGR/摇杆取消，当前 `Gimbal_Stop()` 没有清除它。应以明确的 MANUAL/VISION/BENCH
参考来源仲裁替代隐式覆盖，并遥测实际参考来源。现有台架测试可以保留直接角度入口，
视觉测试应明确退出 BENCH。

### 2. 参考推进限速与速度环目标限幅是不同的量

当前视觉 Pitch 限速为 300 deg/s，在 20 ms 周期下允许参考每次最多推进 6°。
但角度控制器仍可输出到 5000 deg/s；300 deg/s 并没有直接限制 `omega_ref`。
对小于 6° 的帧间抖动，这个参考限速也未必起到平滑作用。

应分别设计参考速度/加速度约束、角度控制器的速度输出限幅和最终电调给定限幅。

### 3. 新帧锁存解决了重复累加，但没有解决图像延迟的姿态对齐

目前把旧图像解算得到的相对角与处理时刻的 IMU 角相加；目标报文含 seq，未含图像
采集时间戳。因此在云台运动期间，仍存在不同时间基准混用的风险。
需要对齐视觉观测时刻的姿态，或在一致的世界坐标中生成角度目标，再做预测/延迟补偿。
当前 `Gimbal_Update()` 未使用目标速度字段做运动预测。

### 4. GM6020 的“电流命令”命名与当前 CAN 模式不符

当前驱动对 GM6020 选择 `0x1FF/0x2FF` 帧。DJI 官方说明把这组帧定义为电压给定；
新固件电流控制采用 `0x1FE/0x2FE`，且需开启电机对应模式。
因此本工程 GM6020 的速度环输出和所谓 current feedforward 应先理解为当前协议的
控制量，不能直接当作 mA、实际转矩电流，或认定已闭合 C 板电流环。
实际反馈电流与 CAN 给定也不应直接按同一标度比较。

### 5. 重力补偿仍为零

当前接线位置是速度控制器之后的前馈叠加，这个位置符合补偿负载的用途。
但默认系数为 0。此前静态采样存在速度积分达到限幅的情况；视觉外层不能替代
负载补偿和内环调试，需要在多个 Pitch 姿态检查保持输出与积分余量。

## 视觉环应增加的位置与接口

在 `Gimbal_Update()` 当前的新视觉帧处理段中，将“几何误差直接全量修正”提炼为独立
`VisionAimController_Update()`，输出最终要跟踪的 IMU 角度目标，再交给现有参考约束
和角度/速度闭环。该接口为设计建议，当前源码没有这个函数。

建议的初始形式：

```text
每个新视觉帧：
    e_vis = 经外参/符号校准后的目标视线角误差
    angle_correction = Cv(e_vis, dt_frame)
    theta_goal = 同时刻姿态基准 + angle_correction + 固定 trim

应用周期：
    theta_ref = 参考约束(theta_goal)

电机周期：
    omega_ref = 角度控制器(theta_ref - theta_imu)
    actuator_ref = 速度控制器(omega_ref - omega_imu) + 负载前馈
```

`Cv` 初期可以是比例修正加滤波/限幅，几何直接修正相当于使用单位比例的基础形式。
积分、微分和运动前馈需在延迟、噪声、丢帧行为明确后设计；同一帧不应重复积分。
目标丢失、目标切换和控制来源变化应有明确的状态冻结、复位及参考衔接策略。

速度闭环的响应带宽应高于角度闭环，视觉外反馈再慢一层。执行频率相同并不表示
带宽相同；更新任务频率本身也不能保证闭环带宽。调试顺序应由内向外：
负载/方向与输出模式 → 速度环 → 角度环 → 视觉外反馈 → 多角度和运动目标复测。

## 外部依据

- [DJI GM6020 使用说明 v1.4](https://rm-static.djicdn.com/tem/17348/RoboMaster%20GM6020%E7%9B%B4%E6%B5%81%E6%97%A0%E5%88%B7%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E20231013.pdf)：电压/电流 CAN 模式及给定量。
- [MathWorks：串级控制设计](https://www.mathworks.com/help/control/ug/designing-cascade-control-system-with-pi-controllers.html)：内环应比外环响应更快。
