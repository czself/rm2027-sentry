# Pitch 在线自动调参

## 独立相机云台录波与评分

独立相机云台固件的 USART6 输出 21 路 JustFloat，115200 8N1。录波工具也接受旧版 18 路帧，
旧版录波的实际电流、电机温度和编码器总角列为空。用 VOFA+ 写入 `PA` 或
`PS` 时，先下拨 SA 并核对增益回读。关闭 VOFA+ 的串口连接后，从仓库根目录启动录波。
保持纸质标记可见，等云台静止后沿一个方向移动标记一次并保持到录波结束。反向和每组增益
各录一个新 CSV。录波脚本只读串口。

```bash
python3 tools/pitch_tuning/camera_pitch_capture.py capture /dev/ttyACM0 pitch-up.csv --seconds 8
python3 tools/pitch_tuning/camera_pitch_capture.py score pitch-up.csv --loop angle
```

`--loop angle` 用目标角和实测角计算超调、稳态误差和稳定时间，并用限速后的角度参考计算
跟踪误差积分。`--loop speed` 用角速度参考和实测速度评分，反映串级运行时的速度跟踪。
目标和参考都要维持在同一个平台。稳定时间从检测到指令变化起算，直到反馈持续进带。
`settling_s: null` 表示录波窗口内未确认稳定。报告同时给出实装增益和峰值 CAN 电压给定。
失去视觉跟随、解除使能、换参或板端时间断档会使该轮无效。

## Pitch 拉簧台架测量与拟合

使用带 `motor_current_raw` 回读的台架固件，先确定试验角窗。相机台架的目标角受使能角 ±8°
和绝对 ±12° 的交集约束。试验窗在实测机械限位和当前固件目标角窗之内，并为运动超调留出余量。
先从角度较小的一侧缓慢靠近各测试角并停稳，再从角度较大的一侧反向测一轮。两轮使用同一组
目标角，每个方向至少五个不同角度。录波末尾保持稳定至少 0.6 秒，碰限位或触碰机构的点整段剔除。
每个稳态点保留一份 `camera_pitch_capture.py capture` CSV。以下角窗仅用于演示命令格式。

```bash
python3 tools/pitch_tuning/pitch_spring_fit.py hold increasing up-*.csv --safe-range -5 5 > increasing.csv
python3 tools/pitch_tuning/pitch_spring_fit.py hold decreasing down-*.csv --safe-range -5 5 > decreasing.csv
python3 tools/pitch_tuning/pitch_spring_fit.py fit increasing.csv decreasing.csv --safe-range -5 5
```

在两个方向共有的角度段内，工具把两条曲线的中点作为保持负载估计，把半差作为迟滞估计。
可直接输入 `direction,angle_deg,torque_nm` 稳态 CSV。采用原始电流时，先用已知外力矩对电机实际
反馈做标定，再传入 `--calibration NM_PER_COUNT ZERO_COUNT`。标定比例包含安装方向的正负号，
保持力矩的正向和角度正向一致。未标定时仍可拟合电流曲线。

要同时拟合拉簧，增加 `--fixed X Y --moving X Y --hook-angle DEG --spring-count 2`。坐标以
Pitch 轴心为原点，单位 mm，两挂点都在 `DEG` 对应的同一个实际姿态测量。取正 X 朝前，
正 Y 朝角度正向转动的一侧，例如 Pitch 低头为正时正 Y 朝下。`--axial-offset MM` 输入两孔沿轴向
错开的距离。两根弹簧按左右镜像且同规格建模。结果给出每根弹簧的最短和最长挂距、工作行程、
刚度、两端张力、力臂过零角以及实测角窗内的预计剩余力矩。`--min-tension N` 可指定最短挂距
处每根拉簧所需的最低张力。若实际使用范围比试验窗更大，在统一角度零位后，用
`--working-range MIN MAX` 对整个工作范围计算挂距和张力。剩余力矩仅在双向均有采样的范围内报告。
工作挂距用于核对安装空间和允许拉伸；拉簧自由长度还取决于厂家
初拉力。零刚度、零预紧或力臂过零时，应结合剩余力矩及安装位置核对拟合结果。

## 54 路固件的自动调参

`auto_tune.py` 观测 UART6 的 54 通道 JustFloat 遥测（50 Hz），用现有
`PA / PS / PR / PT` 在线命令自动调 Pitch PID。台架专用。

## 前提

- 固件开启 `ROBOT_TUNING_TELEMETRY_ENABLE=1`，USART6 = 115200 8N1
  （DAP 虚拟串口 `/dev/ttyACM0` 或 USB-TTL）。
- 遥控在线、SA 上拨、**SB 中位（AUTO_ALIGN）**、Pitch 在行程中段。
- 视觉链路在线且 `TRACKING=1`、目标静止。自动激励依赖 `PT` trim 平移
  锁存的视觉参考；视觉没接管时目标不会动，脚本会拒绝调参。
- 台架状态，手不要放在俯仰机构内。

## 快速开始

```bash
# 只读监控，不发任何命令
python3 auto_tune.py --monitor

# 就绪 + 激励验证（会发一次 PT 阶跃并恢复）
python3 auto_tune.py --check --yes

# 自动调参（默认调 speed_ki / angle_kp / speed_kp / angle_kd）
python3 auto_tune.py --auto --yes --amplitude 2.0
```

## 原理

- **激励**：`PT <base+A>` 让视觉参考跳变 A 度，记录 Pitch 的跟随响应；
  试验结束后恢复 trim。
- **代价**：归一化 IAE、稳态误差、超调、调节时间、电流，速度积分长时间
  饱和额外加罚。所有指标扣除阶跃前基线并按实际阶跃幅值归一化。
- **优化**：坐标下降。每个参数在 `×0.6 / ×0.8 / ×1.25 / ×1.6` 和当前值
  中选优，默认一轮。
- **无效试验**：参考不稳定、轴没动（静摩擦卡住）、安全状态变化 → 代价
  `+inf`，不会污染参数选择。

## 安全

- 只在 `safety=ACTIVE / output_stop=0 / 遥控在线 / SB=中位` 时发命令。
- 候选增益有保守上下限（小于固件允许值）。
- 试验期间角度误差 / 角速度 / 电流越限立即中止。
- 退出（含 Ctrl-C）恢复启动时的增益和 trim；断电也会恢复编译默认值。
- 增益只写 RAM。确认结果后把打印出的 `robot_config.h` 片段回填并重新构建。

## 结果怎么看

- 每组候选的代价和每次试验的指标都会打印，并保存为 JSON。
- 全部试验都是 `axis did not move (stiction)`：轴卡在静摩擦死区，先解决
  机械/摩擦，调增益没有意义。
- `no reference step: vision TRACKING=0?`：视觉没有接管。先恢复视觉、
  确认 SB 中位；或在固件里加一条直接设 Pitch 参考的 `PG <deg>` 命令，
  让自动调参摆脱对视觉的依赖。
- 默认结束后恢复基线增益；加 `--apply-best` 可保留最佳值做进一步实车验证。

## 在线奖励驱动模式（online_rl.py）

适合**视觉未接管、由操作手制造阶跃**的台架：你在 SB 下位用摇杆调位置、再切
中位自动跟随；脚本按目标角变化自动切试验段、打分、在线调参。

```bash
python3 online_rl.py --yes --batch 2 --window 2.5
```

工作方式：

1. 目标角变化超过 `--min-step`（默认 0.5°）时切一段：变化前 0.3 s 基线 +
   变化后 2.5 s 响应；
2. 按下面的奖励函数给这一段打分；
3. 累计 `--batch` 段后比较当前参数与历史最佳：更好就接受，更差就回退；
4. 然后轮流改一个增益（乘性扰动），继续等你操作。

奖励函数（越高越好）：

```
J = 0.45*E + 0.25*O + 0.20*T + 0.10*V
reward = -J + 惩罚

E = 平均跟踪误差 / |阶跃|
O = 最大超调 / |阶跃|
T = 调节时间 / 响应窗口
V = 控制输出逐帧变化 / v_scale

惩罚：积分饱和 >40%      -0.5
      轴没动（<20% 阶跃） -3.0
      振荡过零超过 3 次   -0.1/次
      窗口内目标仍在移动  -0.2
      峰值电流超过限制    -1.0
无效段：参考不稳、安全状态变化、帧太少、阶跃太小、
        阶跃超限（--max-step）、机械滑脱（--slip-o）
```

搜索策略：

- **ε-greedy**：默认 20% 概率随机探索一个参数，其余按当前阶段扰动；
- **分阶段**：默认 `speed_kp -> speed_ki -> speed_kd -> angle_kp -> angle_kd`，
  连续 `--plateau`（默认 2）次拒绝后进入下一阶段；
- **自适应扰动**：接受时放大搜索范围，拒绝时缩小（有下限）；
- **历史最优**始终保存；默认退出恢复基线，`--apply-best` 保留最佳；
- 每组默认要求正反两个方向（`--no-require-both` 可关闭）；
- 每段响应、汇总、批次决策都写 CSV（`--outdir`，默认按时间命名目录）。

脚本**不发任何运动指令**，只改 PA/PS 增益。换参数时会等待轴安静并清空
当前试验段；看到“下一个候选”时最好停一下操作，避免把换参瞬态算进下一段。

## 常用参数

| 参数 | 默认 | 说明 |
| --- | ---: | --- |
| `--amplitude` | 2.0 | PT 阶跃幅值（deg），太小会被静摩擦吃掉 |
| `--window` | 2.5 | 阶跃后记录时长（s） |
| `--trials` | 1 | 每个候选的阶跃次数，>1 时正负交替 |
| `--params` | speed_ki,angle_kp,speed_kp,angle_kd | 要调的增益 |
| `--apply-best` | 关 | 结束后保留最佳增益 |
| `--out` | 自动命名 | JSON 报告路径 |
