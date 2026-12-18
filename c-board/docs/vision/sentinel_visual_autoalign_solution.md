# 哨兵视觉自动跟随专项解决方案

更新日期：2026-10-22

状态：方案设计，尚未开始实现。

本文针对当前工程中与“哨兵视觉自动跟随”有关的缺口，给出可以逐项实施和验收的方案。当前正式固件已经具备通用视觉协议、目标帧接收、云台角度跟随和失效降级能力，但仍然缺少哨兵机器人 profile、目标 ID 统一、裁判系统联动、弹道补偿、自动投送以及真实设备闭环验收。

本文只把职责分到正确的一侧：视觉主机负责图像、目标板、目标跟踪和目标预测；电控负责协议校验、目标授权、云台闭环、投送安全和最终执行许可。电控不在 MCU 上重新实现图像识别或复杂目标跟踪。

## 1. 当前基线和问题边界

正式链路位于 `components/devices/vision/`、`applications/robot/gimbal/` 和 `applications/robot/robot_app.c`：

```text
ET08 SB 中位
  -> ROBOT_CONTROL_AUTO_ALIGN
  -> RmVisionLink_SetAutoAim()
  -> USART1 接收 0xA5 / 52 B 目标帧
  -> CRC、长度、有限值、TRACKING、在线状态检查
  -> gimbal.c 使用 x/y/z 计算相对 Yaw/Pitch 增量
  -> 云台角度环、软限位和电机命令
```

当前已存在的保护：

- 自动跟随关闭、目标未跟踪、目标超时、NaN/Inf 或云台处于速度/制动状态时不接管。
- 视觉掉线后约 250 ms 清除目标可用性，云台回到当前姿态保持。
- 自动跟随只改变云台角度参考，底盘、投送和安全门仍由原控制路径管理。
- 协议、解算和在线状态主机测试已通过，但真实串口、外参、方向、延迟和云台闭环尚未完成。

当前问题不是一个单点 bug，而是三个层次同时缺失：

1. **机器人身份层**：工程没有明确的哨兵 profile，无法决定哨兵的模式、目标筛选、裁判约束和投送规则。
2. **视觉控制层**：目标 ID 没有进入控制决策，速度/自转信息没有形成预测目标，自动投送没有安全闭环。
3. **现场验收层**：相机外参、Yaw 方向、投送速度、链路延迟、目标丢失和实板停机没有量化记录。

## 2. 目标架构

哨兵版本应形成以下数据流：

```text
相机/目标板识别
  -> panel_tracker / ballistic solver
  -> gimbal_link 下的目标快照
  -> serial_driver 52 B 目标帧
  -> vision_link（CRC、长度、序号、有限值、授权、超时）
  -> SentinelTargetPolicy（目标类型、优先级、预测状态）
  -> GimbalAimController（角度参考、限速、软限位）
  -> FireAuthorization（裁判限制、目标状态、扳机、安全门）
  -> ShootController（摩擦轮、供料、卡弹恢复）
```

必须保持以下不变量：

- 所有目标坐标在协议边界明确为 `gimbal_link`，不得混入 `odom` 或世界坐标。
- 视觉目标只能提出角度和投送建议，最终输出必须经过电控安全门、裁判限制和操作手授权。
- 任一链路超时、协议错误、目标非法、INS 失效、云台电机失效、投送器异常或 SA 下位，都必须清除视觉接管和自动投送许可。
- 目标状态、投送控制许可和电机命令使用固定容量、可观测的快照，不使用运行时堆分配。
- 旧 `master_process` 协议不得与正式 `vision_link` 同时初始化。

## 3. 问题一：没有哨兵专用机器人 profile

### 3.1 现状

当前正式应用以 RM2026 步兵结构为基础，ET08 的 SB 中位进入通用 `ROBOT_CONTROL_AUTO_ALIGN`。仓库没有哨兵专用的模式、设备绑定、云台/底盘关系或投送策略。协议文档只把 `TARGET_ID=6` 标作哨兵目标，并不等于本机已经是哨兵。

### 3.2 解决方案

新增编译期机器人 profile，避免在步兵代码中堆叠哨兵条件：

```text
applications/robot/config/
  robot_config.h                 # 通用默认值
  profiles/infantry_config.h     # 现有步兵配置
  profiles/sentinel_config.h     # 新增哨兵配置
  profiles/sentinel_binding.c    # 哨兵电机、云台、视觉和投送绑定
```

新增配置项：

```c
#define ROBOT_PROFILE_SENTINEL 2U
#define ROBOT_PROFILE ROBOT_PROFILE_SENTINEL

#define SENTINEL_AUTO_ALIGN_ENABLED 1U
#define SENTINEL_AUTO_DELIVER_ENABLED 0U /* 首阶段必须为 0 */
#define SENTINEL_TARGET_POLICY SENTINEL_TARGET_POLICY_RIVAL_ONLY
#define SENTINEL_REQUIRE_REFEREE 1U
```

第一阶段不改变已有电机控制算法，只抽象绑定和策略接口：

```c
bool SentinelProfile_Init(void);
void SentinelProfile_GetInputPolicy(SentinelInputPolicy *out);
void SentinelProfile_Update(const SentinelRuntimeInput *input,
                            SentinelRuntimeOutput *output);
```

`RobotApp_Init()` 根据 profile 选择绑定；`Gimbal_Update()` 和 `Deliver_Update()` 只消费 profile 输出，不直接判断 `ROBOT_PROFILE`。这样步兵和哨兵可以共享协议、限位和安全服务。

### 3.3 具体改动

1. 新增 `sentinel_config.h`，只放哨兵硬件、模式、目标和投送控制参数。
2. 将现有 `robot_config.h` 中与机器人身份有关的常量拆到 profile；通用的 IMU、协议和安全参数留在公共配置。
3. 在 CMake 中增加 `ROBOT_PROFILE` 编译选项，并让正式 ELF 在链接时只包含一个 profile。
4. 新增哨兵 profile 的最小主机测试，验证模式映射和默认安全状态。
5. 第一版只接入云台和视觉，不宣称哨兵底盘运动或自动投送已经完成。

### 3.4 验收

- 构建步兵 profile 和哨兵 profile 时，符号表不会同时出现两套机器人绑定。
- 哨兵 profile 默认不开自动投送，视觉链路可以独立启动。
- profile 未初始化、配置非法或设备绑定失败时，所有电机输出关闭。
- 现有步兵主机测试不因新增哨兵 profile 回归失败。

### 3.5 哨兵的“旋转 + 自动跟随”组合模式

普通 `ROBOT_CONTROL_AUTO_ALIGN` 只适合底盘不主动旋转、Yaw 松杆后进入角度保持的场景。哨兵通常需要底盘持续旋转扩大搜索范围，同时让云台继续接受视觉目标。因此不能简单把现有 `SPIN` 改名成自动跟随；应增加一个明确的组合模式，并让“是否旋转”和“是否允许视觉接管”成为两个独立属性。

建议在 `applications/robot/include/robot_types.h` 增加：

```c
ROBOT_CONTROL_SPIN_ALIGN
```

并提供统一判断函数，替代各模块散落的枚举比较：

```c
static inline bool RobotControl_IsSpin(RobotControlMode_e mode)
{
    return mode == ROBOT_CONTROL_SPIN || mode == ROBOT_CONTROL_SPIN_ALIGN;
}

static inline bool RobotControl_IsAutoAim(RobotControlMode_e mode)
{
    return mode == ROBOT_CONTROL_AUTO_ALIGN || mode == ROBOT_CONTROL_SPIN_ALIGN;
}
```

`gimbal.c` 使用 `RobotControl_IsAutoAim()` 开启视觉链路，`chassis.c` 使用 `RobotControl_IsSpin()` 保持小陀螺底盘行为。进入或退出任一旋转模式时仍按现有逻辑复位 Yaw 速度环；视觉只在 Yaw 处于角度保持态时更新角度参考，速度/制动阶段由操作手优先，避免两个控制源同时写同一个参考。

遥控映射由 profile 决定：步兵 profile 可以保留 SB 上档为普通 `SPIN`，哨兵 profile 将对应开关位置映射为 `SPIN_ALIGN`。不要在公共 ET08 适配器里硬编码“所有机器人上档都是哨兵自动跟随”。

组合模式的验收至少包括：

- 底盘持续旋转时，视觉目标仍能被接收、过滤和记录；
- Yaw 速度态期间不发生视觉角度抢占，转速降为零并进入角度保持后才接管；
- 视觉丢失时云台保持当前姿态，底盘仍按旋转模式运行；
- SA 下位、遥控失联、INS 失效或任务故障同时清除旋转和视觉接管；
- `SPIN`、`AUTO_ALIGN` 和 `SPIN_ALIGN` 的模式切换都覆盖 PID reset、参考对齐和日志。

## 4. 问题二：`TARGET_ID` 定义不统一

### 4.1 现状

正式文档使用 `0=outpost、1..5=目标机器人、6=哨兵、7=基地`；旧兼容模块却使用 `6=outpost、7=sentry、8=base`。目标 ID 只占 3 bit，旧模块的 `BASE=8` 无法线上表达。正式云台目前也不根据目标 ID 做策略分支。

### 4.2 解决方案

建立一个唯一的公共目标枚举，协议、上位机和下位机全部引用同一份定义：

```c
typedef enum {
    RM_VISION_TARGET_OUTPOST = 0,
    RM_VISION_TARGET_HERO = 1,
    RM_VISION_TARGET_ENGINEER = 2,
    RM_VISION_TARGET_INFANTRY_3 = 3,
    RM_VISION_TARGET_INFANTRY_4 = 4,
    RM_VISION_TARGET_INFANTRY_5 = 5,
    RM_VISION_TARGET_SENTRY = 6,
    RM_VISION_TARGET_BASE = 7,
} RmVisionTargetId;
```

建议放在 `components/devices/vision/vision_protocol.h`，并同步到上位机 `packet.hpp` 或等价公共头。协议字段仍保持 3 bit，不扩展帧长度。

### 4.3 兼容策略

- `master_process.h` 不再定义自己的 `Target_Type_e`；兼容模块改为引用 `RmVisionTargetId`。
- 旧协议若必须保留，必须标记为 legacy，并明确“旧 ID 不可直接用于正式哨兵链路”。
- 对旧模块的 `OUTPOST=6/SENTRY=7/BASE=8` 不做静默兼容；要么完成显式转换，要么从兼容 target 移除。
- 在协议解码后记录 `target_id`，未知值只允许进入诊断，不得自动投送。

### 4.4 测试

新增 `vision_target_id_test.c`：

- 每个枚举值编码、解码后保持一致。
- `SENTRY` 编码为 `6`，`BASE` 编码为 `7`。
- 越界值被拒绝或明确映射到 `UNKNOWN`，不发生截断后误识别。
- 上位机和下位机使用同一组 8 个测试向量逐字节对拍。

## 5. 问题三：哨兵目标没有进入目标筛选和优先级策略

### 5.1 现状

当前只检查 `TRACKING=1`、浮点有限和链路在线。目标 ID、目标板数量、目标距离和目标更新序号只用于协议或日志，不参与“是否允许接管”。因此它是通用目标跟随，不是哨兵目标策略。

### 5.2 解决方案

在 `vision_link` 和云台控制之间增加纯逻辑策略层：

```c
typedef struct {
    bool tracking;
    bool finite;
    RmVisionTargetId target_id;
    uint8_t panels_num;
    float distance_m;
    uint16_t seq;
    uint32_t received_ms;
} SentinelTargetSnapshot;

typedef enum {
    SENTINEL_TARGET_REJECT = 0,
    SENTINEL_TARGET_ACCEPT,
    SENTINEL_TARGET_HOLD,
} SentinelTargetDecision;

SentinelTargetDecision SentinelTargetPolicy_Evaluate(
    const SentinelTargetSnapshot *target,
    const SentinelTargetPolicyConfig *config);
```

默认策略建议：

- 只接受视觉目标，不接受本方 ID 或未知 ID。
- `SENTRY` 作为可跟踪的视觉目标类型，但不因 ID 是哨兵就绕过 TRACKING、距离、有限值或超时检查。
- 目标切换时要求连续若干帧稳定，避免在多个目标之间瞬间跳转。
- 目标丢失时短时间保持当前角度，超时后回到手动/姿态保持；不保持上一目标继续追击。
- 目标距离过近、位置在云台机械不可达区域或目标板数量非法时，只允许诊断，不允许接管。

目标选择建议由上位机负责排序，电控只做安全过滤和有限的优先级兜底。电控不应复制完整 tracker。

### 5.3 需要增加的字段

协议现有 `seq` 可用于新鲜度检查。建议在运行时快照中增加：

- 接收时间戳 `received_ms`；
- 上一帧目标 ID 和连续稳定计数；
- 目标切换次数、拒绝原因和最后有效距离；
- `target_id`、`panels_num` 的合法范围检查。

### 5.4 验收

- 哨兵目标 ID=6 的合法跟踪帧可以接管云台。
- 未知 ID、本方 ID、TRACKING=0、超时和非法目标板数量不能接管。
- 目标从步兵切换到哨兵时，不出现单周期大角度跳变。
- 目标切换和丢失的日志包含原因，而不是只输出 `idle`。

## 6. 问题四：没有自动投送闭环

### 6.1 现状

目标帧中的 `DELIVER_ADVICE` 只是预留位，当前 `Deliver_Update()` 只消费遥控 SC/SD。视觉可以控制云台，但不能触发投送器。这是有意的安全边界，但不满足需要自动投送的哨兵场景。

### 6.2 解决方案：两阶段启用

自动投送必须先实现“许可”，再实现“执行”。不要让视觉帧直接调用供料电机。

第一阶段新增投送控制许可状态：

```c
typedef enum {
    RM_DELIVER_BLOCKED = 0,
    RM_DELIVER_TRACKING,
    RM_DELIVER_ALIGNED,
    RM_DELIVER_AUTHORIZED,
} RmFireAuthorizationState;

typedef struct {
    bool operator_enable;
    bool auto_deliver_switch;
    bool referee_allows;
    bool heat_allows;
    bool pellet_allows;
    bool gimbal_aligned;
    bool target_fresh;
    bool target_deliver_advice;
    bool deliver_motors_healthy;
} RmFireAuthorizationInput;
```

只有全部条件成立时才产生 `AUTHORIZED`：

1. SA 安全门开启且遥控链路有效；
2. 操作手明确打开自动投送开关；
3. 视觉目标在线、TRACKING 稳定且目标新鲜；
4. 云台角度误差和角速度低于阈值；
5. 裁判系统允许发弹、热量和剩余发弹量满足限制；
6. 摩擦轮、供料和相关电机健康；
7. 未发生急停、任务故障、目标切换锁定或链路降级。

`DELIVER_ADVICE` 只能作为一个必要条件，不能作为唯一条件。默认配置仍为关闭，必须由哨兵 profile 和遥控开关显式打开。

### 6.3 执行策略

- 单发：每次授权只产生一个离散 deliver token，等待供料完成或超时后才能产生下一个。
- 连发：按裁判允许的射频和热量余量产生有限速 token，不允许由视觉帧率直接决定投送频率。
- 视觉丢帧、云台误差超限、裁判数据过期或 SA 下位时，立即撤销授权并关闭供料；摩擦轮是否保持由 profile 的安全策略决定，默认一起关闭。
- 供料卡住、反馈超时或电机过流时，清除授权并进入需要人工复位的故障状态。

### 6.4 测试和验收

主机测试覆盖所有许可组合，至少包括：目标丢失、热量达到上限、剩余发弹量为零、云台未跟随、SA 下位、自动投送开关关闭和电机掉线。

实板必须先验证“任何一项条件不满足都不出弹”，再验证单发 token、连发节流和卡弹恢复。自动投送未完成这些验收前，哨兵 profile 必须保持 `SENTINEL_AUTO_DELIVER_ENABLED=0`。

## 7. 问题五：没有利用目标速度和弹道信息

### 7.1 现状

目标帧携带 `vx/vy/vz/v_yaw/r1/r2/dz`，下位机目前只使用 `x/y/z` 计算当前角度。下位机不做弹道解算，也没有时间戳对应的延迟补偿，因此现在只能称为当前目标跟随。

### 7.2 解决方案

弹道预测放在上位机。上位机根据：

- 目标位置和速度；
- 目标自转角速度、两层半径和高度差；
- 子投送速度度和实测飞行时间；
- 相机到输出口外参；
- 串口、控制环和执行器延迟；

计算预测命中点，再把预测后的 `(x,y,z)` 发送给 MCU。MCU 仍然只负责：

- 检查所有 11 个浮点字段有限；
- 检查位置距离、最大角度和目标新鲜度；
- 对 Yaw/Pitch 参考做单周期限速；
- 在机械限位和安全状态下拒绝非法参考。

### 7.3 时间模型

两侧使用 `seq` 和本地单调时间估计延迟：

```text
t_hit = t_capture + t_tracker + t_serial + t_control + distance / pellet_speed
target_predict = target_position + target_velocity * (t_hit - t_capture)
```

如果上位机无法估计时间，必须把预测时间置为零并在诊断中标出“无提前量”，不能用过期速度盲目外推。

`pellet_speed` 不再使用永久常量：首阶段可以仍由 profile 提供，但必须加入有效范围、来源和时间戳；接入裁判系统后以裁判数据为主，实测标定值作为回退。

### 7.4 逐步实施

1. 先在上位机离线回放中验证位置预测，不改 MCU 控制。
2. 增加 `prediction_valid`、`prediction_ms` 和 `pellet_speed_source` 诊断字段；必要时扩展协议版本，而不是复用未定义 bit。
3. 用静态目标、匀速目标、旋转目标分别比较无提前量和有提前量误差。
4. 只有误差、稳定性和超时行为有记录后，才允许自动投送使用预测结果。

## 8. 问题六：裁判系统和视觉串口冲突

### 8.1 现状

`VISION_ENABLE` 和 `REFEREE_ENABLE` 当前共用 USART1，编译期互斥。裁判结构中已有 `0x020D` 哨兵自主决策信息，但默认不启用，也没有参与目标颜色、投送速度、热量或发弹许可。

### 8.2 解决方案

哨兵正式 profile 必须重新分配硬件接口，推荐：

```text
USART1：视觉链路，921600 8N1
UART/USART 另一独立端口：裁判系统，按官方协议配置
遥控端口：保持当前 profile 绑定
```

如果板上没有足够串口，不能通过软件把两种协议硬塞进同一个端点。应在板级资源中明确：

1. 新增 `SENTINEL_VISION_UART` 和 `SENTINEL_REFEREE_UART`；
2. 给每个端口独立 DMA、接收缓冲、dispatch 和 daemon；
3. 编译期检查视觉、裁判、遥控、调试和调参端口不能重复；
4. 只有端口资源确认后，才允许 `SENTINEL_REQUIRE_REFEREE=1` 构建。

### 8.3 裁判数据适配

在裁判模块之上增加只读快照，不让视觉模块直接访问原始协议结构：

```c
typedef struct {
    bool online;
    uint32_t timestamp_ms;
    uint8_t rival_color;
    uint16_t robot_id;
    float pellet_speed_mps;
    float heat_limit;
    float heat_current;
    uint16_t pellet_remaining;
    bool sentry_strategy_valid;
    uint32_t sentry_strategy_bits;
} RefereeCombatSnapshot;
```

快照过期时，颜色和投送速度只能回退到 profile 的安全值；热量、发弹量和哨兵策略信息过期时，自动投送必须禁止。

### 8.4 验收

- 视觉和裁判可以同时收发 10 分钟，双方 CRC/丢帧计数为零或在阈值内。
- 关闭裁判端口时，视觉自动跟随仍可手动跟随，但自动投送被禁止。
- 裁判热量、发弹量、投送速度变化能在投送控制快照中看到并影响授权。
- `0x020D` 数据只影响哨兵策略模块，不直接改写云台角度或电机命令。

## 9. 问题七：目标颜色、投送速度和外参仍是调试常量

### 9.1 解决方案

将参数分为三类：

| 参数 | 来源 | 失效行为 |
| --- | --- | --- |
| 目标颜色 | 裁判系统 | 使用 profile 默认值并禁止自动投送 |
| 投送速度 | 裁判系统/实测标定 | 无有效值时使用保守值，禁止高风险自动投送 |
| 相机到云台/输出口外参 | 标定文件和版本化校准记录 | 外参无效时只允许手动，不允许自动投送 |

新增 `CombatCalibrationSnapshot`，携带 `source`、`timestamp`、`version` 和校验结果。上位机启动时必须确认外参版本与当前哨兵 profile 匹配；版本不匹配只能进入诊断模式。

### 9.2 标定流程

1. 固定云台零位和相机安装，记录板号、镜头、分辨率和安装方向。
2. 用标定板或已知目标板距离采集多个位置，求相机到 `gimbal_link` 的平移和旋转。
3. 用静态目标验证 Yaw/Pitch 误差，并分别记录左偏、右偏、上方、下方目标。
4. 用已知投送速度和距离测量飞行时间；将结果写入带版本的配置，而不是直接改宏。
5. 将标定版本、固件 SHA、上位机 commit 和接线记录写入验收 JSON。

## 10. 问题八：旧视觉模块和正式链路并存

### 10.1 处理原则

`master_process.c` / `serial_frame_protocol.c` 保留给历史 demo，但不能成为哨兵正式路径。它当前存在未完成 flags 解析、旧数据结构和不同 ID 约定。

### 10.2 具体方案

- 正式哨兵 target 只链接 `rm_components_runtime` 中的 `vision_link`、`vision_link_state` 和 `vision_protocol`。
- 兼容 target 不得被 `sentinel` profile 链接。
- 在 CI 中增加符号/依赖检查：哨兵 ELF 不得出现 `VisionInit`、`VisionSend` 或旧协议符号。
- 如果必须迁移旧 demo，先写适配层把旧帧转换为新 `RmVisionTarget`，禁止两套协议同时初始化 UART。
- 最终完成迁移后删除旧模块，或在文档中明确其只可用于历史测试。

## 11. 问题九：实板闭环和可观测性不足

### 11.1 诊断字段

现有文本日志 `align ACTIVE ...` 还不够支撑哨兵验收。新增结构化快照，至少包含：

- `link_online`、`target_valid`、`target_usable`；
- 当前目标 ID、目标板数量、目标序号和接收年龄；
- 目标拒绝原因：未授权、未知 ID、TRACKING=0、超时、非法浮点、距离非法、目标切换锁定；
- Yaw/Pitch 目标角、当前角、误差、限速后的参考；
- 视觉帧率、CRC 错误、重同步字节、接收延迟；
- 投送控制许可状态、裁判快照年龄、热量、剩余发弹量和自动投送拒绝原因。

优先以固定结构体和低频诊断输出实现，不在高频控制任务中格式化大量文本。调参通道空间不足时，至少保留每秒一行可解析日志，并记录累计计数和最近一秒增量。

### 11.2 实板验收顺序

1. **串口层**：只收遥测，确认 921600 8N1、TX/RX 引脚和连续帧。
2. **协议层**：发送固定目标帧，确认 CRC、序号、目标 ID 和有限值拒绝。
3. **自动跟随门控**：SB 非中位时发送目标，确认云台不接管；切到中位后必须等待新帧。
4. **静态目标**：目标在正前、左、右、上、下五个位置，验证方向和角度误差。
5. **相对坐标**：转动云台，确认目标随 `gimbal_link` 更新后不会正反馈跑偏。
6. **降级**：停止目标帧，确认 250 ms 内退出自动跟随并保持当前姿态；底盘和投送不中断。
7. **异常输入**：NaN、Inf、零水平距离、超限角度、错误 ID、TRACKING=0，确认全部安全拒绝。
8. **动态目标**：匀速横移、绕圈和目标切换，记录跟踪误差、延迟和限速行为。
9. **裁判联动**：验证颜色、投送速度、热量、剩余发弹量和 `0x020D` 快照。
10. **自动投送**：最后才打开，在悬空/禁发条件下先验证许可状态，再验证受控单发和连发。

每项记录固件 SHA、上位机 commit、profile、标定版本、接线、供电、目标距离、日志和结论。任何一项失败都保留原始数据，不用“看起来能动”替代验收证据。

## 12. 测试计划

### 12.1 主机测试

新增或扩展以下测试：

| 测试 | 覆盖内容 |
| --- | --- |
| `sentinel_profile_test` | profile 绑定、模式和默认安全值 |
| `vision_target_id_test` | ID 编码、解码、哨兵/基地边界和未知值 |
| `sentinel_target_policy_test` | 目标筛选、稳定计数、切换、超时和拒绝原因 |
| `deliver_authorization_test` | 安全门、裁判、热量、发弹量、云台误差和目标新鲜度 |
| `ballistic_prediction_test` | 静态、匀速、旋转目标预测和无效投送速度降级 |
| `referee_snapshot_test` | 裁判帧解析、过期、字段范围和哨兵信息 |
| `vision_integration_test` | 视觉状态到云台/投送控制快照的完整纯逻辑链 |

### 12.2 构建检查

- 哨兵 profile Debug/Release 均可交叉编译。
- 哨兵 ELF 通过堆、stdio、C++ runtime 和 ELF 段权限审计。
- 哨兵 ELF 不包含旧视觉符号，也不同时链接两套视觉协议。
- `VISION_ENABLE=0`、裁判关闭和自动投送关闭的构建仍可通过。

### 12.3 故障测试

- UART 拔出、DMA 半帧、CRC 错误、长度错误和随机噪声；
- 上位机停止发送、目标 ID 快速切换、TRACKING 反复抖动；
- INS 无效、云台电机掉线、供料电机卡住；
- 裁判数据过期、热量超限、发弹量为零、投送速度越界；
- SA 下位、遥控 failsafe、任务健康失败和 MCU 复位。

所有故障测试的共同验收是：不产生新的非零非法电机命令，且恢复路径有明确状态，不靠重启自动绕过安全门。

## 13. 实施顺序

按依赖关系分四个里程碑：

### M1：协议和身份统一

- 合并唯一 `RmVisionTargetId`。
- 修正旧兼容模块的 ID 文档或隔离其转换层。
- 新增哨兵 profile 骨架，默认自动投送关闭。
- 增加 `ROBOT_CONTROL_SPIN_ALIGN`，把底盘旋转和视觉接管拆成两个可组合属性。
- 加入 ID、profile 和旧符号构建检查。

验收：主机测试通过，哨兵 profile 可以编译，正式 ELF 不含旧视觉入口；`SPIN_ALIGN` 模式切换和安全退出通过主机测试。

### M2：目标策略和观测

- 实现 `SentinelTargetPolicy`。
- 增加目标年龄、切换锁定、拒绝原因和结构化诊断。
- 保持现有云台角度控制，不改变投送行为。

验收：目标筛选、目标切换、丢失和错误输入全部有主机测试。

### M3：裁判、标定和弹道

- 分配独立裁判串口。
- 接入颜色、投送速度、热量、发弹量和 `0x020D` 快照。
- 上位机完成外参、延迟和目标预测；MCU 只接收预测后的目标。

验收：双串口连续运行、标定版本匹配、预测回放误差有记录。

### M4：投送控制和实板闭环

- 实现 `FireAuthorization`，首版只允许手动确认下的单发。
- 再根据实测稳定性决定是否开放连发。
- 按本文实板顺序完成自动跟随、降级和安全验收。

验收：任何安全条件失败都撤销投送控制许可；自动投送通过故障测试后才能打开 profile 开关。

## 14. 完成标准

只有同时满足以下条件，才能把哨兵视觉自动跟随标记为完成：

- 哨兵 profile、协议 ID 和上位机映射统一；
- 正式固件只使用一套视觉链路；
- 目标筛选、切换、超时和拒绝原因有测试与诊断；
- 相机外参、Yaw 方向、投送速度和链路延迟有版本化记录；
- 裁判数据与视觉端口可同时稳定运行；
- 自动投送由独立安全许可控制，视觉不能直接驱动供料；
- 主机测试、交叉编译、故障测试和实板闭环全部有证据；
- 任何未完成项都在验收记录中明确标记为 `PARTIAL`，不能用协议编译通过代替实板完成。

## 15. 验证方案和通过效果

“能编译”只能证明代码入口存在，不能证明哨兵自动跟随完成。验收必须从静态检查一路到真实设备闭环，所有阶段都要保存命令、版本、日志和结果。任何只在主机模拟器中通过、没有实板证据的项目，最多标记为 `PARTIAL`。

### 15.1 验证分层

| 层级 | 目的 | 必须有的证据 |
| --- | --- | --- |
| L0 静态审计 | 确认依赖、协议和旧模块边界正确 | `rg` 结果、CMake target、符号审计、配置快照 |
| L1 主机纯逻辑 | 验证状态机、目标策略、投送控制和预测数学 | `ctest` 输出、失败注入结果 |
| L2 固件构建 | 验证正式 profile 能编译、链接和资源可用 | Debug/Release 构建日志、ELF/HEX/BIN、内存报告 |
| L3 桌面串口闭环 | 验证协议和相对坐标跟随，不依赖相机 | `vision_serial_stub` 日志、CRC/帧率/收发统计 |
| L4 台架实板 | 验证真实 UART、IMU、云台、电机和安全门 | 串口日志、示波器/逻辑分析仪、视频和测量表 |
| L5 运行验收 | 验证动态目标、裁判、投送控制和长时间稳定性 | 10 分钟链路记录、动态跟踪数据、投送控制事件记录 |

L0～L2 可以在没有硬件时完成；L3 只能证明协议和控制链路；只有 L4、L5 全部通过，才可以称为哨兵视觉自动跟随完成。

### 15.2 问题一：哨兵 profile 和 `SPIN_ALIGN`

验证步骤：

1. 分别配置 infantry、sentinel 两个 profile，执行干净构建。
2. 用 `nm -C` 或链接 map 检查每个 ELF 只有一个机器人绑定，没有同时链接两个 profile。
3. 在主机测试中覆盖 `FOLLOW`、`AUTO_ALIGN`、`SPIN`、`SPIN_ALIGN` 的切换。
4. 台架上让底盘旋转，观察 Yaw 速度态、制动态和角度保持态的切换。
5. 在 `SPIN_ALIGN` 中发送固定目标，确认底盘继续旋转且云台只在角度保持态跟随。

达到以下效果才算通过：

- sentinel profile Debug/Release 都能构建，正式 ELF 不含 infantry-only 绑定。
- `SPIN_ALIGN` 进入后底盘旋转方向、速度和限幅与 `SPIN` 一致。
- Yaw 处于速度/制动阶段时，视觉帧不会直接改写角度参考；进入角度保持后最多一个控制周期开始接管。
- 视觉掉线只取消云台接管，不会停止本来仍然安全的底盘旋转；SA、遥控失联、INS 失效和任务故障仍能在一个控制周期内关闭全部输出。
- 模式切换 100 次无 PID 积分残留、参考突跳或非有限输出。

### 15.3 问题二：目标 ID 统一

验证步骤：

1. 运行目标 ID 编解码测试，覆盖 0～7、未知值、空帧和坏 CRC。
2. 对上位机和 MCU 使用同一组 8 个二进制向量做逐字节对拍。
3. 用 `nm` 和源码搜索确认正式 profile 不引用旧 `Target_Type_e`、`VisionInit` 或旧帧入口。
4. 发送 ID=6 的哨兵目标、ID=7 的基地目标和未知 ID，观察策略和日志。

达到以下效果才算通过：

- `OUTPOST=0`、`HERO=1`、`ENGINEER=2`、`INFANTRY3..5=3..5`、`SENTRY=6`、`BASE=7` 在两侧完全一致。
- 不存在编码为 8 的线上值；未知值不会被截断后当成合法目标。
- 正式固件只有一套视觉协议，旧兼容模块不能被哨兵 profile 初始化。
- ID=6 能进入合法目标策略，但不能绕过 TRACKING、有限值、距离和超时检查。

### 15.4 问题三：目标筛选、切换和丢失

验证步骤：

1. 主机注入连续合法哨兵帧、TRACKING=0、未知 ID、本方 ID、非法目标板数量和超时序列。
2. 注入目标 A/B 交替帧，记录切换锁定计数和角度参考变化。
3. 在台架上让目标从正前移动到左右两侧，再停止发送目标。

默认通过阈值：

| 指标 | 通过标准 |
| --- | --- |
| 合法目标接管 | 连续收到配置要求的稳定帧后接管，不能使用自动跟随开启前的旧帧 |
| 非法目标 | 0 次进入云台角度参考和投送控制许可 |
| 目标超时 | 不超过 250 ms 清除 `target_usable`；之后只保持当前角度 |
| 目标切换 | 切换期间不出现超过单周期限幅的角度跳变 |
| 日志可追溯性 | 每次拒绝有明确原因，不能只显示 `idle` |

全部注入序列中，非法帧导致的非零视觉接管命令必须为 0 次。

### 15.5 问题四：自动投送安全许可

验证步骤：

1. 主机运行 `deliver_authorization_test`，枚举每一个许可输入的开/关组合。
2. 在未装弹、断开投送电机或使用硬件禁止投送夹具的情况下做台架测试。
3. 注入 `DELIVER_ADVICE=1`，分别改变 SA、自动投送开关、TRACKING、云台误差、裁判热量、剩余发弹量和电机健康状态。
4. 验证单发 token、连发节流、目标丢失撤销和供料超时恢复。

达到以下效果才算通过：

- 任一必要条件不满足时，投送控制状态不是 `AUTHORIZED`，供料命令为 0。
- 连续注入 100 次非法或不完整视觉建议，误触发次数为 0。
- 合法单发请求只产生 1 个 deliver token；重复帧不会重复发弹。
- 云台误差、角速度、目标年龄任一超过阈值时立即撤销许可。
- SA 下位、遥控 failsafe、裁判数据过期、热量超限、发弹量为零、电机掉线或任务故障时，自动投送在一个控制周期内停止。
- 自动投送未完成 L4/L5 前，sentinel profile 的 `SENTINEL_AUTO_DELIVER_ENABLED` 必须保持 0。

### 15.6 问题五：弹道提前量和预测

验证步骤：

1. 用离线轨迹生成器生成静止、匀速横移、匀速升降和目标自转数据。
2. 分别运行无提前量和有提前量两种算法，记录预测位置、命中角和误差。
3. 使用真实投送速度、距离和延迟测量结果回放，不把默认 15 m/s 当作实测证据。
4. 在台架上先只观察角度参考，再在禁发条件下观察预测跟随，最后才进入受控投送验证。

建议的首版通过阈值：

- 静止目标预测位置误差不超过 2 cm，角度误差不超过 0.5°。
- 匀速目标在标定距离和速度范围内，预测角误差比无提前量至少降低 30%。
- 预测时间始终为有限值且不超过配置上限；投送速度无效时不外推、不自动投送。
- 目标速度、投送速度或时间戳异常时，系统退回当前目标角度跟随，并在诊断中标记 `prediction_invalid`。
- 动态目标不会因预测一次跳变超过 Yaw/Pitch 单周期限幅。

### 15.7 问题六：裁判系统和双串口

验证步骤：

1. 用静态检查确认视觉、裁判、遥控、调试和调参端口没有重复。
2. 同时连接视觉主机和裁判模拟器，持续发送目标帧及裁判帧至少 10 分钟。
3. 改变目标颜色、投送速度、热量、剩余发弹量和 `0x020D` 哨兵信息，观察快照和投送控制状态。
4. 停止裁判数据但保持视觉目标，确认云台仍可手动/基础自动跟随，自动投送被禁止。

通过标准：

- 10 分钟内视觉和裁判两路 CRC 错误、格式错误、DMA 溢出和软件队列丢失均为 0。
- 任一路过期不会污染另一条链路的目标或状态。
- 裁判颜色/投送速度更新在规定刷新窗口内进入 combat snapshot；热量、发弹量和哨兵策略过期立即阻止自动投送。
- `0x020D` 只改变哨兵策略快照，不直接写入云台或电机命令。

### 15.8 问题七：颜色、投送速度和外参标定

验证步骤：

1. 为每块板建立标定记录：板号、镜头、分辨率、相机内参、相机到云台外参、输出口偏置、固件 SHA、上位机 commit。
2. 用至少 5 个距离、左右各 3 个方位、上下各 2 个高度采集静态目标。
3. 计算未标定和标定后的 Yaw/Pitch 残差。
4. 用裁判投送速度和实测投送速度分别回放，确认来源和时间戳进入诊断。

通过标准：

- 静态目标在标定工作空间内平均角度残差不超过 0.5°，最大残差不超过 1.0°。
- 外参版本不匹配、缺失或校验失败时，只允许手动控制，禁止自动投送。
- 投送速度有效范围、来源和年龄均可在日志中确认；没有有效投送速度时自动投送保持关闭。
- 同一标定版本在重新上电后重复测试，结果差异不超过 0.2°。

### 15.9 问题八：旧视觉模块隔离

验证步骤：

1. 构建哨兵正式 ELF，执行：

```sh
arm-none-eabi-nm -C build/sentinel/firmware/rm_f407/app.elf \
  | rg 'VisionInit|VisionSend|master_process|serial_frame_protocol'
```

2. 构建兼容 demo，确认旧模块只存在于兼容 target，不进入正式哨兵 target。
3. 启动日志中检查 UART 初始化次数和端点 owner，确保视觉端点只注册一次。

通过标准：

- 哨兵正式 ELF 中旧视觉符号数量为 0。
- 视觉 UART 只存在一个接收端点和一个 daemon。
- 任何旧头文件误引用都在编译期失败，而不是运行时抢占 UART。

### 15.10 问题九：实板闭环

必须按以下顺序执行，不能跳过前置项：

| 阶段 | 场景 | 通过效果 |
| --- | --- | --- |
| P0 串口 | 921600 8N1 连续收发 10 min | `crc_errors=0`、`format_errors=0`、`resync_bytes=0`、无丢帧 |
| P0 手动隔离 | SB 非自动跟随位置仍发送目标 | 云台完全不被视觉接管 |
| P0 静态跟随 | 正前、左、右、上、下目标 | 方向正确，稳态误差平均 ≤2°、最大 ≤3° |
| P0 相对坐标 | 转动云台和底盘 | 目标不持续跑偏，不出现单向转到底 |
| P0 降级 | 停止视觉帧/拔串口 | ≤250 ms 清除视觉接管，底盘和投送不被误停 |
| P0 安全门 | SA 下位、遥控 failsafe、INS 故障 | 一个控制周期内全部电机输出为 0 |
| P1 限位 | 目标角度超出 Pitch 范围 | 绝不超过 `[-30°, +20°]` |
| P1 异常 | NaN/Inf、错误 ID、坏 CRC | 0 次非法电机参考，日志有拒绝原因 |
| P1 动态 | 匀速横移、绕圈、目标切换 | 不出现超过限速的跳变，跟踪误差有记录 |
| P2 长稳 | 双串口、视觉、IMU、日志同时运行 30 min | 无任务卡死、堆/栈越界、DMA 溢出和未解释复位 |
| P2 投送控制 | 禁发夹具/受控环境 | 许可逻辑与投送 token 计数完全一致，无误触发 |

其中“稳态误差”定义为目标连续稳定 2 秒后的角度误差；“一个控制周期”按当前 20 ms 控制周期计算。若实际 profile 修改周期或限位，必须在验收记录中更新阈值，不能沿用旧数字。

## 16. 验收证据模板

每一项测试保存一个记录文件，例如 `docs/validation/sentinel_autoalign/<date>-<case>.json`，至少包含：

```json
{
  "case": "P0-static-left",
  "result": "PASS",
  "firmware_sha256": "...",
  "firmware_commit": "...",
  "vision_commit": "...",
  "profile": "sentinel",
  "calibration_version": "...",
  "hardware": "board/revision/probe/uart",
  "configuration": {
    "vision_baud": 921600,
    "vision_timeout_ms": 250,
    "main_loop_period_ms": 20
  },
  "metrics": {
    "crc_errors": 0,
    "target_age_max_ms": 42,
    "yaw_error_mean_deg": 1.2,
    "yaw_error_max_deg": 2.1,
    "false_deliver_count": 0
  },
  "artifacts": ["log.txt", "capture.bin", "photo.mp4"],
  "operator": "...",
  "notes": "..."
}
```

没有原始日志、固件 hash、配置和指标的口头结论，不算验收证据。

## 17. 最终 PASS / PARTIAL / BLOCKED 判定

### PASS

必须同时满足：

- L0、L1、L2、L3、L4、L5 全部完成；
- 所有 P0 项通过，P1 项没有未解释失败；
- 自动投送只在独立 `FireAuthorization` 许可下工作，100 次非法条件注入误触发为 0；
- 30 分钟双串口长稳运行没有未解释复位、内存破坏、DMA 溢出或任务卡死；
- 目标切换、视觉丢失、裁判过期、SA 下位和电机故障均有可复现的安全结果；
- 每个结论都有对应记录文件、日志和版本信息。

### PARTIAL

协议、主机测试、交叉编译或桌面闭环通过，但缺少实板动态跟踪、标定、裁判双串口或投送控制验收时，标记为 `PARTIAL`。此状态可以用于继续开发，不能宣称比赛可用。

### BLOCKED

出现以下任一情况时标记为 `BLOCKED`：

- 无法获得目标硬件、串口资源、标定数据或裁判测试源，导致关键 P0/P1 无法执行；
- 同一故障连续三次复测仍无法定位或恢复；
- 安全门、自动投送或电机停止路径的结果无法证明为安全；
- 固件、上位机和标定版本无法固定，测试结果不可复现。

在 `BLOCKED` 状态下，自动投送必须关闭，哨兵 profile 只能保留手动/诊断能力。

