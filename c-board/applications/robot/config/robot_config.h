/**
 * @file robot_config.h
 * @brief 机器人应用配置文件 - 所有参数集中于此
 * @date 2026-07-22
 * @note 修改参数后必须重新编译；完整说明见 docs/motor/control_parameter_reference.md
 *
 * 参数标记：
 * - [核心] 直接决定整车速度、射频或机械工作范围，上机前必须确认；
 * - [标定] 与本车几何、安装方向或零位绑定，更换机构后重新测量；
 * - [PID]  闭环参数，只能结合对应遥测逐步调整；
 * - [保护] 超时、限幅、就绪或故障阈值，不用于补偿正常控制性能；
 * - [派生] 由核心/标定参数计算，禁止脱离公式单独填写；
 * - [固定] 协议、硬件连接或控制拓扑，通常不属于调参项。
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "main.h"

/*============================================================================
 * 机器人 profile 选择 —— 编译期二选一
 *
 * 只有构建哨兵固件时需要把 ROBOT_PROFILE_SENTINEL 设为 1。
 * 步兵作为默认 profile，无需修改任何已有配置常量。
 *============================================================================*/
#ifndef ROBOT_PROFILE_INFANTRY
#define ROBOT_PROFILE_INFANTRY 1U
#endif
#ifndef ROBOT_PROFILE_SENTINEL
#define ROBOT_PROFILE_SENTINEL 0U
#endif

#if (ROBOT_PROFILE_INFANTRY + ROBOT_PROFILE_SENTINEL) != 1U
#error "Exactly one robot profile must be enabled (INFANTRY or SENTINEL)"
#endif

#if ROBOT_PROFILE_SENTINEL
#include "profiles/sentinel_config.h"
#endif

/*============================================================================
 * 机器人应用调试系统配置
 *============================================================================*/
#ifndef MINIMAL_DEBUG_ENABLE
/*
 * [核心-调试] VOFA Pitch 调参期间关闭通用日志，避免文本输出占用 USART6
 * 或被误认为 JustFloat 数据。需要切回文本联调时，再打开本开关并关闭遥测。
 */
#define MINIMAL_DEBUG_ENABLE                        0U /* VOFA 调参时关闭文本/RTT输出 */
#endif

#define MINIMAL_DEBUG_MODE_TEXT                     (1U << 0) /* [固定] 文本日志位 */
#define MINIMAL_DEBUG_MODE_VOFA                     (1U << 1) /* [固定] 旧 VOFA 日志位 */
#define MINIMAL_DEBUG_MODE                          MINIMAL_DEBUG_MODE_TEXT /* 仅在总开关为 1 时生效 */

#define MINIMAL_DEBUG_UART_PORT                     6U      /* [固定] 通用文本日志串口 */
#define MINIMAL_DEBUG_UART_TIMEOUT_MS               100U    /* [保护] 阻塞文本发送超时 */
#define MINIMAL_DEBUG_UART_BAUDRATE                 115200U /* [固定] 文本日志波特率 */
#define MINIMAL_DEBUG_ALLOW_MIXED_STREAM            0U   /* 0: 单串口禁止Text+VOFA混发 */

#define MINIMAL_DEBUG_MOD_SYSTEM                    1U /* 以下仅在文本日志总开关为 1 时生效 */
#define MINIMAL_DEBUG_MOD_INPUT                     1U
#define MINIMAL_DEBUG_MOD_CHASSIS                   1U
#define MINIMAL_DEBUG_MOD_GIMBAL                    1U
#define MINIMAL_DEBUG_MOD_DELIVER                     0U

#define MINIMAL_DEBUG_TEXT_PERIOD_MS                200U /* 文本周期 5 Hz */
#define MINIMAL_DEBUG_VOFA_PERIOD_MS                20U  /* 旧 VOFA 周期 50 Hz */
#define GIMBAL_DEBUG_DETAIL_PERIOD_MS               100U /* 云台详细文本周期 10 Hz */

/*
 * 独立调参遥测：不复用通用日志任务，不执行字符串格式化。
 * 当前使用 UART6 向 VOFA+ 发送 JustFloat 自定义通道。
 */
#ifndef ROBOT_TUNING_TELEMETRY_ENABLE
/*
 * 当前用于自动跟随 Pitch 在线调参：USART6 只输出 VOFA JustFloat，
 * 并从同一 UART 的 RX DMA 接收 ASCII 参数命令。
 */
#define ROBOT_TUNING_TELEMETRY_ENABLE            1U /* [核心-调试] 云台在线调参遥测 */
#endif
#define ROBOT_TUNING_UART_PORT                    6U      /* [固定] 当前使用 USART6 */
#define ROBOT_TUNING_UART_BAUDRATE                115200U /* [固定] VOFA+ 波特率 */
#ifndef ROBOT_TUNING_TASK_PERIOD_MS
#define ROBOT_TUNING_TASK_PERIOD_MS               20U     /* [核心-调试] 50 Hz 采样周期 */
#endif

#if ROBOT_TUNING_UART_PORT == 1U
#define ROBOT_TUNING_UART_HANDLE huart1
#elif ROBOT_TUNING_UART_PORT == 3U
#define ROBOT_TUNING_UART_HANDLE huart3
#elif ROBOT_TUNING_UART_PORT == 6U
#define ROBOT_TUNING_UART_HANDLE huart6
#else
#error "Unsupported ROBOT_TUNING_UART_PORT, use 1/3/6."
#endif

/* 桥接到bsp_log */
#ifndef BSP_LOG_USE_UART
#define BSP_LOG_USE_UART                            0 /* 通用日志不得占用调参串口 */
#endif
#ifndef BSP_LOG_UART_PORT
#define BSP_LOG_UART_PORT                           MINIMAL_DEBUG_UART_PORT
#endif

#if (!MINIMAL_DEBUG_ENABLE) || ((MINIMAL_DEBUG_MODE & MINIMAL_DEBUG_MODE_TEXT) == 0)
#ifndef DISABLE_LOG_SYSTEM
#define DISABLE_LOG_SYSTEM 1
#endif
#endif

#if MINIMAL_DEBUG_UART_PORT == 1U
#define MINIMAL_DEBUG_UART_HANDLE huart1
#elif MINIMAL_DEBUG_UART_PORT == 3U
#define MINIMAL_DEBUG_UART_HANDLE huart3
#elif MINIMAL_DEBUG_UART_PORT == 6U
#define MINIMAL_DEBUG_UART_HANDLE huart6
#else
#error "Unsupported MINIMAL_DEBUG_UART_PORT, use 1/3/6."
#endif

/*============================================================================
 * 遥控后端：[固定] 编译期只允许选择一个，不进行运行时仲裁或自动回退。
 *============================================================================*/
#define ROBOT_REMOTE_BACKEND_ET08 1U
#define ROBOT_REMOTE_BACKEND_DT7  2U
#define ROBOT_REMOTE_BACKEND_VT   3U

#ifndef ROBOT_REMOTE_BACKEND
#define ROBOT_REMOTE_BACKEND ROBOT_REMOTE_BACKEND_ET08
#endif

#if (ROBOT_REMOTE_BACKEND != ROBOT_REMOTE_BACKEND_ET08) && \
    (ROBOT_REMOTE_BACKEND != ROBOT_REMOTE_BACKEND_DT7) &&  \
    (ROBOT_REMOTE_BACKEND != ROBOT_REMOTE_BACKEND_VT)
#error "ROBOT_REMOTE_BACKEND must select exactly one supported backend"
#endif

#if MINIMAL_DEBUG_ENABLE &&                                            \
    ((((ROBOT_REMOTE_BACKEND == ROBOT_REMOTE_BACKEND_ET08) ||    \
       (ROBOT_REMOTE_BACKEND == ROBOT_REMOTE_BACKEND_DT7)) &&    \
      (MINIMAL_DEBUG_UART_PORT == 3U)) ||                              \
     ((ROBOT_REMOTE_BACKEND == ROBOT_REMOTE_BACKEND_VT) &&       \
      (MINIMAL_DEBUG_UART_PORT == 6U)))
#error "Debug UART conflicts with the selected remote-control backend"
#endif

#if ROBOT_TUNING_TELEMETRY_ENABLE &&                               \
    ((((ROBOT_REMOTE_BACKEND == ROBOT_REMOTE_BACKEND_ET08) ||   \
       (ROBOT_REMOTE_BACKEND == ROBOT_REMOTE_BACKEND_DT7)) &&   \
      (ROBOT_TUNING_UART_PORT == 3U)) ||                           \
     ((ROBOT_REMOTE_BACKEND == ROBOT_REMOTE_BACKEND_VT) &&      \
      (ROBOT_TUNING_UART_PORT == 6U)))
#error "Tuning UART conflicts with the selected remote-control backend"
#endif

#if MINIMAL_DEBUG_ENABLE && ROBOT_TUNING_TELEMETRY_ENABLE &&       \
    (MINIMAL_DEBUG_UART_PORT == ROBOT_TUNING_UART_PORT)
#error "Generic debug and tuning telemetry cannot share one UART"
#endif

/*============================================================================
 * 系统配置
 *============================================================================*/
#define MAIN_LOOP_PERIOD_MS             20U    /* [核心-时序] 应用控制周期，50 Hz */
#define MOTOR_STABILIZE_TIME_MS         2000U  /* [保护] 上电后注册电机前等待 2 s */
#define ROBOT_CPU_FREQUENCY_MHZ      168U   /* [固定] STM32F407 主频 */
#define ROBOT_IMU_INIT_TIMEOUT_MS    15000U /* [保护] INS 初始化最长等待时间 */

/* [标定] C 板 IMU 相对云台正方向的安装欧拉角偏置 (deg)，默认 0。 */
#ifndef INS_MOUNT_YAW_DEG
#define INS_MOUNT_YAW_DEG            0.0f
#endif
#ifndef INS_MOUNT_PITCH_DEG
#define INS_MOUNT_PITCH_DEG          0.0f
#endif
#ifndef INS_MOUNT_ROLL_DEG
#define INS_MOUNT_ROLL_DEG           0.0f
#endif

/* FreeRTOS迁移阶段任务周期：控制环保持minimal基线，快环独立调度。 */
#define ROBOT_INS_TASK_PERIOD_MS         1U  /* [核心-时序] IMU 更新周期，1 kHz */
#define ROBOT_MOTOR_TASK_PERIOD_MS       5U  /* [核心-时序] DJI 电机闭环周期，200 Hz */
#define ROBOT_HEALTH_TASK_PERIOD_MS      5U  /* [保护] 守护与任务健康检查周期 */
#define ROBOT_DIAGNOSTICS_TASK_PERIOD_MS 10U /* [固定] 文本诊断任务调度周期 */

/* 20 ms 控制任务失活时，5 ms 电机任务独立执行的命令租约。 */
#define ROBOT_MOTOR_COMMAND_TIMEOUT_MS    100U /* [保护] 应用 100 ms 未续命则电机清零 */

#if ROBOT_MOTOR_COMMAND_TIMEOUT_MS <= MAIN_LOOP_PERIOD_MS
#error "ROBOT_MOTOR_COMMAND_TIMEOUT_MS must exceed one control period"
#endif
#if ROBOT_MOTOR_COMMAND_TIMEOUT_MS >= 0x80000000UL
#error "ROBOT_MOTOR_COMMAND_TIMEOUT_MS exceeds the wrap-safe range"
#endif

/* 任务健康判定：连续超期、心跳丢失或栈余量不足均触发安全停机。 */
#define ROBOT_TASK_STARTUP_GRACE_MS           100U /* [保护] 调度启动宽限 */
#define ROBOT_TASK_HEARTBEAT_PERIODS            4U /* [保护] 允许丢失的任务周期数 */
#define ROBOT_TASK_DEADLINE_TOLERANCE_PERCENT  25U /* [保护] 单周期超期容差 */
#define ROBOT_TASK_MAX_CONSECUTIVE_OVERRUNS     3U /* [保护] 连续超期判故障次数 */
#define ROBOT_TASK_MIN_STACK_FREE_WORDS        64U /* [保护] 最低剩余栈，单位 word */
#define ROBOT_TASK_STACK_SAMPLE_INTERVAL      100U /* [固定] 栈余量抽样间隔 */

/* Only the health task refreshes IWDG; a stalled scheduler or critical task resets. */
#define ROBOT_HARDWARE_WATCHDOG_TIMEOUT_MS   1000U /* [保护] IWDG 复位时间 */

/*
 * 调试阶段安全策略：SA 使用直接电平门；单个电机掉线只隔离该电机并报警，
 * 不连带关闭其余在线执行器。遥控失联、初始化失败、INS/任务故障仍会停机。
 */
#define ROBOT_SAFETY_REQUIRE_EXPLICIT_REARM  0U /* [核心-安全] 0=SA 电平直接放行 */
#define ROBOT_SAFETY_GATE_ON_MOTOR_HEALTH    0U /* [核心-安全] 0=掉线只报警/隔离 */

#if (ROBOT_SAFETY_REQUIRE_EXPLICIT_REARM > 1U) || \
    (ROBOT_SAFETY_GATE_ON_MOTOR_HEALTH > 1U)
#error "ROBOT_SAFETY_* options must be 0 or 1"
#endif

#if ROBOT_HARDWARE_WATCHDOG_TIMEOUT_MS <= ROBOT_HEALTH_TASK_PERIOD_MS
#error "ROBOT_HARDWARE_WATCHDOG_TIMEOUT_MS must exceed one health period"
#endif

/*============================================================================
 * CAN 总线电机配置：[固定] 改接线或电调 ID 后同步修改，不能用于调速度。
 *============================================================================*/
/* 底盘电机 - CAN1, M3508 */
#define CHASSIS_CAN             hcan1
#define CHASSIS_MOTOR_FR_ID     3U /* 前右 */
#define CHASSIS_MOTOR_FL_ID     2U /* 前左 */
#define CHASSIS_MOTOR_BR_ID     4U /* 后右 */
#define CHASSIS_MOTOR_BL_ID     1U /* 后左 */

/* 云台电机 - GM6020 */
#define YAW_CAN                 hcan1
#define YAW_MOTOR_ID            1U
#define PITCH_CAN               hcan2
#define PITCH_MOTOR_ID          1U

/* 投送电机 - CAN2 */
#define FRICTION_CAN            hcan2
#define FRICTION_LEFT_ID        1U
#define FRICTION_RIGHT_ID       2U
#define LOADER_CAN              hcan2
#define LOADER_MOTOR_ID         6U

/*============================================================================
 * 遥控设备配置 - ET08/DT7/VT。这里只允许设备量程、死区和掉线时间，
 * 禁止加入 m/s、rad/s、deg/s 或机械限位。
 *============================================================================*/
#define RC_UART                   huart3 /* [固定] ET08/DT7 接收串口 */
#define ET08_ONLINE_TIMEOUT_MS      100U /* [保护] 连续无有效 SBUS 帧则掉线 */
#define DT7_ONLINE_TIMEOUT_MS       100U /* [保护] 连续无有效 DBUS 帧则掉线 */
#define ET08_STICK_DEADZONE_RAW      100 /* [标定] 中位实测最大偏移约 74 */
#define ET08_STICK_FULL_SCALE_RAW  660.0f /* [标定] 摇杆单边有效量程 */
#define DT7_STICK_DEADZONE_RAW        10 /* [标定] DT7 中位死区 */
#define DT7_STICK_FULL_SCALE_RAW   660.0f /* [标定] DT7 单边量程 */
#define VT_STICK_DEADZONE_RAW         10 /* [标定] VT 虚拟摇杆死区 */
#define VT_STICK_FULL_SCALE_RAW    660.0f /* [标定] VT 虚拟摇杆单边量程 */

/*============================================================================
 * 图传链路配置 - VT03/VT13 (USART6, 921600bps)
 *============================================================================*/
#define VT_UART                 huart6
#define VT_UART_PORT            6U
#define VT_BAUDRATE             921600U
#define VT_PROTOCOL_FRAME_SIZE  21U
#define VT_ONLINE_TIMEOUT_MS    200U    /* [保护] 图传链路掉线时间 */

/* 键盘按键位定义 */
#define VT_KEY_W                (1U << 0)
#define VT_KEY_S                (1U << 1)
#define VT_KEY_A                (1U << 2)
#define VT_KEY_D                (1U << 3)
#define VT_KEY_SHIFT            (1U << 4)
#define VT_KEY_CTRL             (1U << 5)
#define VT_KEY_Q                (1U << 6)
#define VT_KEY_E                (1U << 7)
#define VT_KEY_R                (1U << 8)
#define VT_KEY_F                (1U << 9)
#define VT_KEY_G                (1U << 10)
#define VT_KEY_Z                (1U << 11)
#define VT_KEY_X                (1U << 12)
#define VT_KEY_C                (1U << 13)
#define VT_KEY_V                (1U << 14)
#define VT_KEY_B                (1U << 15)

/* VT 键盘只生成无量纲意图；真实底盘速度仍由执行层核心参数决定。 */
#define VT_CHASSIS_BASE_INTENT  0.60f /* 普通按键为满量程的 60% */
#define VT_CHASSIS_FAST_MULT    (1.0f / VT_CHASSIS_BASE_INTENT) /* Shift 恢复 100% */
#define VT_CHASSIS_SLOW_MULT    0.50f /* Ctrl 降到普通速度的 50% */

/* VT云台灵敏度 */
#define VT_MOUSE_YAW_INTENT_PER_COUNT   0.010f /* 每个鼠标计数对应的无量纲 Yaw 意图 */
#define VT_MOUSE_PITCH_INTENT_PER_COUNT 0.010f /* 每个鼠标计数对应的无量纲 Pitch 意图 */

/*============================================================================
 * 裁判系统(只读联锁)配置
 *============================================================================*/
#ifndef REFEREE_ENABLE
#define REFEREE_ENABLE                   0U    /* [核心-联锁] 0=调试阶段不依赖裁判链路 */
#endif
#ifndef REFEREE_UART
#define REFEREE_UART                     huart1 /* [固定] 裁判系统串口 */
#endif
#ifndef REFEREE_RX_STALE_MS
#define REFEREE_RX_STALE_MS              500U
#endif
#define REFEREE_CHASSIS_POWER_NOMINAL    80.0f /* [核心] 底盘功率缩放基准，W */
#define REFEREE_CHASSIS_SCALE_MIN        0.30f /* [保护] 功率限制时最小速度比例 */
#define REFEREE_HEAT_STOP_RATIO          0.95f /* [保护] 达到热量上限 95% 后禁止供料 */

#if REFEREE_ENABLE && MINIMAL_DEBUG_ENABLE && (MINIMAL_DEBUG_UART_PORT == 1U)
#error "Debug UART conflicts with the enabled referee link"
#endif

/*============================================================================
 * 视觉链路配置
 *
 * [核心-联锁] VISION_ENABLE 与 REFEREE_ENABLE 共用 USART1，编译期互斥。
 * 裁判系统接口本身不做任何修改；视觉启用时裁判保持关闭即可。
 *
 * 调试阶段上位机（Ubuntu）需要串口权限：
 *   sudo usermod -aG dialout $USER     # 重新登录后生效
 * 或临时：sudo chmod 666 /dev/ttyACM0 /dev/ttyUSB0
 *
 * 协议基线见 docs/vision/vision_protocol.md。
 *============================================================================*/
#ifndef VISION_ENABLE
#define VISION_ENABLE                   1U      /* [核心-联锁] 视觉通信总开关 */
#endif
/* AF phase gating stays off for profiles without an explicit boot default. */
#ifndef VISION_PHASE_FIRE_GATE_DEFAULT
#define VISION_PHASE_FIRE_GATE_DEFAULT  0U
#endif
#define VISION_UART_PORT                1U      /* [固定] 当前使用 USART1 */
#define VISION_BAUDRATE                 921600U /* [固定] 与上位机一致，8N1 */

/* 上位机 60~120 Hz 且非严格定频，超时需容忍抖动；选 250 ms 约 15 个周期。 */
#define VISION_ONLINE_TIMEOUT_MS        250U    /* [保护] 无有效目标帧则视觉离线 */
/* 视觉栈与机器人分开上电，需给上位机启动与相机取流留出时间。 */
#define VISION_STARTUP_GRACE_MS         3000U   /* [保护] 启动宽限，期间不判离线 */
/* 自动跟随模式下按此周期打印一次链路增量计数（rx/crc/tgt/rej）。 */
#define VISION_STATUS_LOG_PERIOD_MS     1000U   /* [核心-调试] 自动跟随状态打印周期 */

/* [核心-调试] Yaw 跟随方向。目标在云台系下偏左（y 为正）时云台应向左转。
 * 本车 IMU yaw 为多圈累计角、正方向待实板确认：若不接管时云台稳定向错误
 * 方向转到底，把这里改为 0U 即可，无需改动解算与测试。 */
#ifndef VISION_YAW_FOLLOW_ENABLE
#define VISION_YAW_FOLLOW_ENABLE        1U
#endif

#if (VISION_ENABLE > 1U) || (VISION_ONLINE_TIMEOUT_MS == 0U) || \
    (VISION_STARTUP_GRACE_MS == 0U) || (VISION_STATUS_LOG_PERIOD_MS == 0U) || \
    (VISION_YAW_FOLLOW_ENABLE > 1U)
#error "VISION_* options must be 1/0 and timeouts nonzero"
#endif

#if VISION_UART_PORT == 1U
#define VISION_UART_HANDLE huart1
#elif VISION_UART_PORT == 6U
#define VISION_UART_HANDLE huart6
#else
#error "Unsupported VISION_UART_PORT, use 1/6."
#endif

#if !ROBOT_PROFILE_SENTINEL && VISION_ENABLE && REFEREE_ENABLE
#error "Vision link and referee share USART1 on infantry; enable only one"
#endif

#if VISION_ENABLE && (VISION_UART_PORT == MINIMAL_DEBUG_UART_PORT) && \
    MINIMAL_DEBUG_ENABLE
#error "Vision UART conflicts with the debug console"
#endif

#if VISION_ENABLE && (VISION_UART_PORT == ROBOT_TUNING_UART_PORT) && \
    ROBOT_TUNING_TELEMETRY_ENABLE
#error "Vision UART conflicts with tuning telemetry"
#endif

/* 遥控后端 ET08/DT7 固定占用 USART3（同上文 3U 的既有写法）。 */
#if VISION_ENABLE && (VISION_UART_PORT == 3U)
#error "Vision UART conflicts with the remote-control receiver"
#endif

/*============================================================================
 * 底盘参数
 *============================================================================*/
/*
 * [核心-底盘最高轮速] M3508 转子参考硬上限，单位 rad/s。
 * 当前 523.599 rad/s = 5000 rpm；四轮解算与最终等比例限速都使用该值。
 * 要整体提高/降低底盘极速，优先调整这里，并同步检查温升、电源和机械强度。
 */
#define M3508_ROTOR_SPEED_LIMIT_RAD_S 523.5987756f

/* [核心-云台速度基准] 仅用于推导手动 Yaw/Pitch 速度，不是最终电流限幅。 */
#define GM6020_SPEED_LIMIT_DEG_S      3600.0f
/* [保护] GM6020 最终 CAN 命令绝对值校验上限；不是角速度。 */
#define GM6020_COMMAND_LIMIT          30000.0f

/* [标定] 全向轮有效滚动半径与左右轮接地点间距，单位 m。 */
#define CHASSIS_WHEEL_RADIUS          0.075f
#define CHASSIS_WHEEL_BASE            0.34f

/* [标定] 标准 M3508 减速箱电机转子/轮轴减速比；更换传动后必须实测。 */
#define CHASSIS_MOTOR_REDUCTION_RATIO 19.20320856f

/*
 * [派生-禁止单独填写]
 * 满意图直接映射到 M3508 配置转速上限，不再设置一层“遥控速度”。
 * 当前最大平移约 2.045 m/s，理论纯旋转约 12.029 rad/s；修改轮径、轮距、
 * 减速比或电机上限后自动变化。平移+旋转超限时四轮在执行层统一缩放。
 */
#define CHASSIS_MAX_TRANSLATION_SPEED \
    (M3508_ROTOR_SPEED_LIMIT_RAD_S * CHASSIS_WHEEL_RADIUS / \
     CHASSIS_MOTOR_REDUCTION_RATIO)
#define CHASSIS_MAX_ROTATION_SPEED_RAD_S \
    (CHASSIS_MAX_TRANSLATION_SPEED / (CHASSIS_WHEEL_BASE * 0.5f))

#define CHASSIS_MOTOR_SPEED_DEADZONE_RAD_S 2.09439510f /* [保护] 非跟随模式 20 rpm 以下清零 */
#define CHASSIS_DEADZONE_VX      0.08f /* [核心-手感] 车体横移命令死区，m/s */
#define CHASSIS_DEADZONE_VY      0.08f /* [核心-手感] 车体前进命令死区，m/s */
#define CHASSIS_DEADZONE_WZ      0.10f /* [核心-手感] 车体旋转命令死区，rad/s */

/*
 * [NAV] 上位机导航接管。
 * - 入口：遥控 SB 中位(AUTO_ALIGN) + SA 使能 + 上位机 0xA6 ENABLE；
 * - 摇杆 / 开关 / 链路超时任一退出后锁存，必须把 SB 拨离中位再回中位
 *   才能重新进入，防止自主运动意外恢复；
 * - NAV 使用独立的细小死区，不能沿用遥控手感死区，否则低速接近被清零。
 */
#define ROBOT_NAV_ENABLE                 1U
#define ROBOT_NAV_ENGAGE_STABLE_MS       80U
#define ROBOT_NAV_STICK_OVERRIDE         0.05f

/*
 * [NAV] 0xA6 帧坐标约定。
 * 0 = 上位机已在底盘 base_link 系（步兵默认）；
 * 1 = 上位机下发云台水平系，C 板按 yaw_offset 旋转到底盘（哨兵 profile）。
 * VX/VY 符号仅用于对齐实车底盘正运动学极性（+1.0f 或 -1.0f）。
 */
#ifndef ROBOT_NAV_CMD_IN_GIMBAL_FRAME
#define ROBOT_NAV_CMD_IN_GIMBAL_FRAME    0U
#endif
#ifndef ROBOT_NAV_VX_SIGN
#define ROBOT_NAV_VX_SIGN                1.0f
#endif
#ifndef ROBOT_NAV_VY_SIGN
#define ROBOT_NAV_VY_SIGN                1.0f
#endif
#define CHASSIS_NAV_DEADZONE_VX          0.005f /* m/s，横移 */
#define CHASSIS_NAV_DEADZONE_VY          0.005f /* m/s，前进 */
#define CHASSIS_NAV_DEADZONE_WZ          0.01f  /* rad/s */
/* [核心-手感] 一阶低通旧值权重：0=无滤波，越接近 1 越平滑也越迟钝。 */
#define CHASSIS_SPEED_FILTER_COEF 0.15f

/*
 * [PID-底盘轮速] 四个 M3508 转子速度环（可选串级电流环）。
 * 速度参考/反馈/误差单位均为 rad/s，输出为 C620 电流命令；MAX_OUT 越小越软。
 */
#ifndef CHASSIS_SPEED_KP
#define CHASSIS_SPEED_KP        229.18312f /* 速度误差的即时电流增益 */
#endif
#ifndef CHASSIS_SPEED_KI
#define CHASSIS_SPEED_KI        2.291831f  /* 消除带载静差，过大将低频振荡 */
#endif
#ifndef CHASSIS_SPEED_KD
#define CHASSIS_SPEED_KD        0.0f       /* 当前关闭，速度反馈噪声大时慎用 */
#endif
#ifndef CHASSIS_SPEED_I_MAX
#define CHASSIS_SPEED_I_MAX     1000.0f    /* [保护] 速度环积分限幅 */
#endif
#ifndef CHASSIS_SPEED_MAX_OUT
#define CHASSIS_SPEED_MAX_OUT   15000.0f   /* [保护] 速度 PID 输出限幅，C620 命令 */
#endif
#ifndef CHASSIS_CLOSE_LOOP_TYPE
#define CHASSIS_CLOSE_LOOP_TYPE (SPEED_LOOP | CURRENT_LOOP)
#endif

/* [固定] 底盘正式路径始终使用速度环；不要通过遥控模式切换闭环拓扑。 */
#define CHASSIS_INIT_LOOP              SPEED_LOOP
#define CHASSIS_RUN_LOOP_STOP          SPEED_LOOP
#define CHASSIS_RUN_LOOP_NORMAL        SPEED_LOOP

/* [标定] 2026-11-06 重装后机械正前方实测 ECD=6820~6821；取 6820。 */
#define YAW_CHASSIS_ALIGN_ECD          6820U
#define YAW_ALIGN_ANGLE_DEG            (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) /* [派生] */
/* [标定] IMU 累计 Yaw 的逻辑零位；仅在对应标定逻辑中使用。 */
#define IMU_YAW_LOGIC_ZERO_TOTAL_DEG   364.30f
/* [标定] 编码器正前方后的亚刻度逻辑修正，通常保持 0。 */
#define YAW_OFFSET_LOGIC_ZERO_DEG      0.0f

/*
 * [PID-底盘跟随] Yaw 相对底盘角误差(rad) -> 底盘角速度(rad/s)。
 * Kp 决定追赶强度；Kd 抑制超调；Ki 当前关闭；MAX 只限制跟随外环，不限制小陀螺。
 */
#define CHASSIS_FOLLOW_WZ_KP           30.0f
#define CHASSIS_FOLLOW_WZ_KI           0.0f
#define CHASSIS_FOLLOW_WZ_KD           0.80f
#define CHASSIS_FOLLOW_WZ_MAX          10.0f       /* [核心] 跟随追赶最大角速度，rad/s */
#define CHASSIS_FOLLOW_WZ_I_MAX_RAD_S  0.26179939f /* [保护] I 项最大贡献，rad/s */

/* Manual FOLLOW can use a separate damping gain and operator Yaw-speed target
 * feedforward. Defaults preserve the existing controller in other profiles. */
#ifndef CHASSIS_MANUAL_FOLLOW_WZ_KD
#define CHASSIS_MANUAL_FOLLOW_WZ_KD CHASSIS_FOLLOW_WZ_KD
#endif
#ifndef CHASSIS_MANUAL_FOLLOW_RATE_FF_GAIN
#define CHASSIS_MANUAL_FOLLOW_RATE_FF_GAIN 0.0f
#endif
/* [保护] 跟随接近正姿态时仅清除小于约 3.33 rpm 的轮电机参考，避免死区过大。 */
#define CHASSIS_FOLLOW_MOTOR_SPEED_DEADZONE_RAD_S 0.34906585f

/*
 * [核心-调试] AUTO_ALIGN / SPIN_ALIGN 时底盘是否继续跟随云台。
 * 0 = 底盘分离（CHASSIS_NO_FOLLOW），架车调云台或纯自动跟随测试时使用；
 * 1 = 保持原行为（非小陀螺模式都跟随）。
 */
#ifndef ROBOT_CHASSIS_FOLLOW_IN_AUTO_ALIGN
#define ROBOT_CHASSIS_FOLLOW_IN_AUTO_ALIGN 0U
#endif

/* [核心-小陀螺转速] 占理论纯旋转能力的比例；当前 0.60 -> 约 7.218 rad/s。 */
#define CHASSIS_SPIN_SPEED_RATIO       0.60f
/* [派生] 实际小陀螺角速度；提高比例会减少留给平移的轮速余量。 */
#define CHASSIS_SPIN_SPEED_RAD_S       \
    (CHASSIS_MAX_ROTATION_SPEED_RAD_S * CHASSIS_SPIN_SPEED_RATIO)

/*============================================================================
 * 云台参数
 *============================================================================*/
/*
 * [核心-云台手动速度] 满摇杆对应的执行层速度/目标推进速率。
 * 当前 Yaw=828 deg/s，Pitch=540 deg/s；遥控层只提供 [-1,1] 意图，不再二次限速。
 */
#define GIMBAL_YAW_MAX_SPEED_DEG_S      (GM6020_SPEED_LIMIT_DEG_S * 0.23f)
#define GIMBAL_PITCH_MAX_SPEED_DEG_S    (GM6020_SPEED_LIMIT_DEG_S * 0.15f)

/* [核心-机械安全] IMU Pitch 软限位：负角抬头、正角低头，对所有控制来源统一生效。 */
/* 2026-11-16 实测真实抬头机械限位约 IMU -23.6°（编码器 99.9°）；
 * 软件留 0.6° 余量，避免一直顶机械限位。 */
#ifndef GIMBAL_PITCH_MIN_DEG
#define GIMBAL_PITCH_MIN_DEG             -23.0f /* 最大抬头约 23°（机械限位 -23.6°） */
#endif
#ifndef GIMBAL_PITCH_MAX_DEG
#define GIMBAL_PITCH_MAX_DEG              20.0f /* 最大低头 20 deg */
#endif
/* [台架] PG 命令设定的绝对 Pitch 参考；摇杆归一化量超过该值即取消。
 * 台架自动调参使用 PG 直接给参考，操作手不碰摇杆。 */
#define GIMBAL_BENCH_REF_STICK_CANCEL     0.05f

/* [标定] 本车正控制轴输出需经驱动反向后才产生正 IMU Pitch；不是遥控方向参数。 */
#define PITCH_MOTOR_OUTPUT_REVERSED         1U

/* [核心-Pitch 归中] 上电/安全门重新放行后的 IMU 角目标，当前回到 0 deg。 */
#define PITCH_STARTUP_CENTER_DEG             0.0f

/* [核心-Yaw 状态切换] 松杆后先用速度环刹停，再锁定当前 IMU 累计角。 */
#define YAW_BRAKE_SPEED_EPS     10.0f /* 进入稳定计数的角速度阈值，deg/s */
#define YAW_BRAKE_STABLE_COUNT  10U   /* 连续满足次数；20 ms 主循环下约 200 ms */
#define YAW_BRAKE_TIMEOUT_MS    220U  /* [保护] 最迟切回角度保持的时间 */

/* [保护] 控制任务异常延迟时，Pitch 单次目标积分最多按 40 ms 计算。 */
#define PITCH_TARGET_INTEGRATION_MAX_DT_MS 40U

/*============================================================================
 * 云台自动跟随接管参数
 *
 * 视觉下线角度目标是"角速度命令"而非绝对角，因此这里只限制视觉角度参考
 * 相对当前姿态的单周期最大推进量。取值为手动满摇杆同量级再放宽约 3 倍：
 * 既能跟上目标阶跃，又不会因目标跳变或跟踪器重收敛把云台猛打。
 *============================================================================*/
/* 远处首次识别时目标 PnP 姿态有噪声；参考推进速率若高于云台最大速度，
 * 云台会追着噪声来回甩。这里取云台最大速度的一半左右：
 *   yaw 828°/s -> 400°/s；pitch 540°/s -> 300°/s。
 * 每 20 ms 周期分别推进 8°/6°，轴能跟上，不再过冲振荡。 */
#ifndef VISION_MAX_RATE_DEG_S
#define VISION_MAX_RATE_DEG_S          400.0f  /* [核心-调试] 角度参考最大推进速率 */
#endif
#ifndef VISION_MAX_RATE_PITCH_DEG_S
#define VISION_MAX_RATE_PITCH_DEG_S    300.0f  /* [核心-调试] Pitch 推进速率上限 */
#endif

/* Profile-specific camera aim calibration; infantry keeps zero trim. */
#ifndef VISION_PITCH_TRIM_DEFAULT_DEG
#define VISION_PITCH_TRIM_DEFAULT_DEG  0.0f
#endif
#ifndef VISION_YAW_TRIM_DEFAULT_DEG
#define VISION_YAW_TRIM_DEFAULT_DEG    0.0f
#endif

/* [保护] 目标水平距离下限：低于该值方位角与仰角无定义，放弃该帧。 */
#define VISION_MIN_HORIZONTAL_DIST_M   0.10f

/* [核心-调试] 视觉图像到 MCU 处理的端到端延迟补偿 (ms)。
 * 用该时刻的历史 IMU 姿态叠加视觉相对角，避免运动中重复叠加旧帧造成甩头过冲。 */
#ifndef VISION_LATENCY_COMP_MS
#define VISION_LATENCY_COMP_MS         0U
#endif

/* Infantry keeps target speed feedforward and mechanical delay disabled. */
#ifndef VISION_SPEED_FF_GAIN
#define VISION_SPEED_FF_GAIN           0.0f
#endif
#ifndef VISION_FIRE_MECH_DELAY_MS
#define VISION_FIRE_MECH_DELAY_MS      0U
#endif

/* Optical world-angle velocity lead and inter-frame prediction; infantry off.
 * VL 0 disables this angular-lead path. AS prediction is independently gated. */
#ifndef VISION_TARGET_LEAD_MS
#define VISION_TARGET_LEAD_MS          0U
#endif
#ifndef VISION_LEAD_EXTRAP_ENABLE
#define VISION_LEAD_EXTRAP_ENABLE      0U
#endif

/* AS 0/1/2: off / automatic plate selection / spinning center-lock.
 * Keep off until the vision host supplies TF-aligned EKF rotor-center states. */
#ifndef VISION_ANTISPIN_MODE
#define VISION_ANTISPIN_MODE           0U
#endif
#if VISION_ANTISPIN_MODE > 2U
#error "VISION_ANTISPIN_MODE must be 0, 1 or 2"
#endif

/* [标定] 光轴台架对准保持 0U；实弹比赛设为 1U，或在线 BC 1 [speed [drag_k]]。
 * speed_override=0 时使用裁判弹速/回退值；空气阻力系数单位为 1/m。 */
#ifndef VISION_BALLISTIC_COMP_ENABLE
#define VISION_BALLISTIC_COMP_ENABLE   0U
#endif
#ifndef VISION_BALLISTIC_DEFAULT_SPEED_MPS
#define VISION_BALLISTIC_DEFAULT_SPEED_MPS 15.0f
#endif
#ifndef VISION_BALLISTIC_AIR_DRAG_K
#define VISION_BALLISTIC_AIR_DRAG_K     0.025f
#endif
#ifndef VISION_BALLISTIC_MAX_COMP_DEG
#define VISION_BALLISTIC_MAX_COMP_DEG   15.0f
#endif
#ifndef GIMBAL_MUZZLE_FORWARD_M
#define GIMBAL_MUZZLE_FORWARD_M        0.0f /* Pitch pivot to tube exit along tube axis */
#endif

/*
 * [核心-调试] 自动跟随所需的上位机侧参数。裁判系统启用后应改为从比赛信息读取，
 * 当前调试阶段先用常量，保证视觉在无裁判链路时也能独立跑通。
 */
#ifndef ROBOT_RIVAL_COLOR
#define ROBOT_RIVAL_COLOR               0U      /* 0=红方 1=蓝方 */
#endif
#define ROBOT_PELLET_SPEED_MPS          15U     /* 投送速度 m/s，需实测标定 */

/*
 * [PID-Yaw 角度外环] IMU 角误差(deg) -> 速度参考(deg/s)。
 * 只在松杆后的 ANGLE 保持态运行，不决定手动摇杆转速。
 */
#ifndef YAW_ANGLE_KP
#define YAW_ANGLE_KP            15.0f
#endif
#ifndef YAW_ANGLE_KI
#define YAW_ANGLE_KI            0.00f
#endif
#ifndef YAW_ANGLE_KD
#define YAW_ANGLE_KD            2.00f
#endif
#define YAW_ANGLE_MAX_OUT       5000.0f /* [保护] 外环速度参考绝对限幅，deg/s */

/* [PID-Yaw 速度内环] IMU GyroZ 误差(deg/s) -> GM6020 电流命令。 */
#ifndef YAW_SPEED_KP
#define YAW_SPEED_KP            18.0f
#endif
#ifndef YAW_SPEED_KI
#define YAW_SPEED_KI            10.0f
#endif
#ifndef YAW_SPEED_KD
#define YAW_SPEED_KD            0.0f
#endif
#ifndef YAW_SPEED_MAX_OUT
#define YAW_SPEED_MAX_OUT       15000.0f /* [保护] 速度 PID 总输出限幅 */
#endif
#define YAW_SPEED_I_MAX         4000.0f  /* [保护] 速度积分项限幅 */

/* [核心-小陀螺 Yaw 前馈] 底盘基座角速度(rad/s) -> GM6020 电流补偿。 */
#ifndef YAW_BASE_RATE_CURRENT_FF_K
#define YAW_BASE_RATE_CURRENT_FF_K          900.0f   /* 前馈增益；过大将顺逆向不对称 */
#endif
#ifndef YAW_BASE_RATE_CURRENT_FF_MAX
#define YAW_BASE_RATE_CURRENT_FF_MAX        10000.0f /* [保护] 前馈绝对限幅 */
#endif
#ifndef YAW_BASE_RATE_FF_LPF
#define YAW_BASE_RATE_FF_LPF                0.85f    /* 旧值权重，越大越平滑/滞后 */
#endif
#define YAW_BASE_RATE_FF_DEADBAND_RAD_S     0.20f    /* 小于该基座角速度不补偿 */

/* [PID-Pitch 角度外环] IMU Pitch 误差(deg) -> 速度参考(deg/s)，始终运行。 */
#ifndef PITCH_ANGLE_KP
#define PITCH_ANGLE_KP          100.0f
#endif
#ifndef PITCH_ANGLE_KI
#define PITCH_ANGLE_KI          0.0f
#endif
#ifndef PITCH_ANGLE_KD
#define PITCH_ANGLE_KD          0.50f
#endif
#define PITCH_ANGLE_MAX_OUT     5000.0f /* [保护] 外环速度参考绝对限幅，deg/s */

/* [PID-Pitch 速度内环] IMU GyroX 误差(deg/s) -> GM6020 电流命令。 */
#ifndef PITCH_SPEED_KP
#define PITCH_SPEED_KP          10.0f
#endif
#ifndef PITCH_SPEED_KI
#define PITCH_SPEED_KI          15.0f
#endif
#ifndef PITCH_SPEED_KD
#define PITCH_SPEED_KD          0.0f
#endif
#ifndef PITCH_SPEED_MAX_OUT
#define PITCH_SPEED_MAX_OUT     15000.0f /* [保护] 速度 PID 总输出限幅 */
#endif
#ifndef PITCH_SPEED_I_MAX
#define PITCH_SPEED_I_MAX       5000.0f  /* [保护] 速度积分项限幅 */
#endif

/* Pitch重力补偿
 * 约定:
 * - 控制坐标统一为 IMU Pitch 正方向；
 * - 本车最终电机执行输出反向，因此保持本车水平姿态需要负的控制轴前馈；
 * - 当前 K=0 是去掉重力补偿后的临时采样配置，不代表最终标定值。
 */
#ifndef PITCH_GRAVITY_FF_K
#define PITCH_GRAVITY_FF_K             (-0.0f) /* [核心-待标定] cos 模型峰值电流系数 */
#endif
#ifndef PITCH_SPRING_FF_K
#define PITCH_SPRING_FF_K              (0.0f)  /* [核心-待标定] 线束/弹簧线性刚度补偿，单位 command/deg */
#endif
#ifndef PITCH_GRAVITY_FF_MAX
#define PITCH_GRAVITY_FF_MAX           4000.0f /* [保护] 重力/弹性前馈绝对限幅 */
#endif
#ifndef PITCH_GRAVITY_HORIZONTAL_DEG
#define PITCH_GRAVITY_HORIZONTAL_DEG   0.0f    /* [标定] 炮管机械水平时 IMU Pitch */
#endif
#ifndef PITCH_FF_LPF
#define PITCH_FF_LPF                   0.8f    /* 旧值权重，越大越平滑/滞后 */
#endif

/* [预留] 旧分离模式位置目标范围；正式 FreeRTOS 云台路径当前未使用。 */
#define GIMBAL_SEPARATE_YAW_MAX_ANGLE    1080.0f

/*============================================================================
 * 投送参数
 *============================================================================*/
/*
 * [核心-摩擦轮转速] M3508 直驱轮目标，单位转子 rad/s。
 * 当前 -733.0383 rad/s = -7000 rpm；绝对值决定投送速度，负号只决定本车安装方向。
 * 左右轮共用同一逻辑目标，右轮由电机反向配置得到相反物理转向。
 */
#ifndef FRICTION_TARGET_SPEED_RAD_S
#define FRICTION_TARGET_SPEED_RAD_S      (-733.0383f)
#endif
/* [核心-启动手感] 每 ms 最大目标变化量；当前约 977 ms 从 0 升到 7000 rpm。 */
#define FRICTION_SPEED_SLEW_RAD_S_PER_MS 0.75f

/* [保护-摩擦轮就绪] 命令达到 98%，且双轮速度误差不超过 8% 持续 150 ms 才允许供料。 */
#define FRICTION_READY_COMMAND_RATIO     0.98f
#define FRICTION_READY_ERROR_RATIO       0.08f
#define FRICTION_READY_HOLD_MS           150U
/* [保护] 已就绪后误差超过 25% 持续 60 ms 才撤销，避免单帧扰动误停。 */
#define FRICTION_READY_DROP_ERROR_RATIO  0.25f
#define FRICTION_READY_DROP_HOLD_MS      60U

/* [标定] M2006 P36；编码器在电机侧，八槽拨盘每发输出轴转过 45 deg。 */
#define LOADER_GEAR_RATIO                 36.0f /* 电机转子/拨盘输出轴减速比 */
#ifndef LOADER_OUTPUT_STEP_DEG
#define LOADER_OUTPUT_STEP_DEG            45.0f /* 八槽拨盘每发的输出轴角度 */
#endif
#define LOADER_DIRECTION_SIGN             1.0f /* [标定] +1/-1 决定正向供料方向 */
/* [派生] 每发电机侧角度：1 * 45 * 36 = 1620 deg，禁止直接写魔数。 */
#define LOADER_ANGLE_STEP                 \
    (LOADER_DIRECTION_SIGN * LOADER_OUTPUT_STEP_DEG * LOADER_GEAR_RATIO)

/* [核心-连投送频] 当前 5 发/s；这是调整连发快慢的首选参数。 */
#ifndef LOADER_CONTINUOUS_DELIVERIES_PER_S
#define LOADER_CONTINUOUS_DELIVERIES_PER_S      5.0f
#endif
/* [派生] 电机侧 8100 deg/s = 1350 rpm；输出轴 37.5 rpm = 5 发/s。 */
#define LOADER_CONTINUOUS_SPEED_DEG_S      \
    (LOADER_ANGLE_STEP * LOADER_CONTINUOUS_DELIVERIES_PER_S)
/* [核心-连发启动] 每 ms 最大目标变化 10 deg/s，约 810 ms 升到 5 发/s。 */
#ifndef LOADER_CONTINUOUS_SLEW_PER_MS
#define LOADER_CONTINUOUS_SLEW_PER_MS      10.0f
#endif

/* [核心-单发速度] 位置目标按 9000 deg/s 推进，理论 180 ms 完成 1620 deg；匹配速度限幅。 */
#define LOADER_SINGLE_REF_SLEW_DEG_PER_MS  9.0f
/* [保护-单发完成判据] 目标到位、角误差和转速同时满足后持续 60 ms 才算完成。 */
#define LOADER_SINGLE_SETTLE_EPS_DEG       15.0f  /* 电机侧角误差，deg */
#define LOADER_SINGLE_SETTLE_SPEED_DEG_S   180.0f /* 电机侧速度绝对值，deg/s=30 rpm */
#define LOADER_SINGLE_SETTLE_MS            60U
/* [保护] 完成后继续位置保持 150 ms；总动作超过 1 s 判超时并停机。 */
#define LOADER_SINGLE_HOLD_MS              150U
#define LOADER_SINGLE_TIMEOUT_MS           1000U
/* [核心-语义] 忙时最多缓存一发；SD 保持上位由执行层锁存，不会重复入队。 */
#define LOADER_SINGLE_QUEUE_LIMIT          1U

/*
 * [保护-连发卡弹] 命令超过目标 60%、实际低于 60 rpm、输出超过限幅 80%，
 * 连续 120 ms 才确认卡弹；随后按正常连发速度反转 120 ms，最多重试两次。
 */
#define LOADER_JAM_DETECT_COMMAND_RATIO     0.60f
#define LOADER_JAM_SPEED_THRESHOLD_DEG_S   360.0f
#define LOADER_JAM_OUTPUT_RATIO             0.80f
#define LOADER_JAM_DETECT_MS                120U
#ifndef LOADER_JAM_REVERSE_SPEED_DEG_S
#define LOADER_JAM_REVERSE_SPEED_DEG_S      (-LOADER_CONTINUOUS_SPEED_DEG_S) /* [派生] */
#endif
#define LOADER_JAM_REVERSE_MS               120U
#define LOADER_JAM_MAX_RETRIES              2U

#if FRICTION_READY_HOLD_MS <= MAIN_LOOP_PERIOD_MS
#error "FRICTION_READY_HOLD_MS must span multiple control updates"
#endif
#if LOADER_JAM_DETECT_MS <= MAIN_LOOP_PERIOD_MS
#error "LOADER_JAM_DETECT_MS must span multiple control updates"
#endif
#if LOADER_JAM_REVERSE_MS <= MAIN_LOOP_PERIOD_MS
#error "LOADER_JAM_REVERSE_MS must span multiple control updates"
#endif
#if LOADER_JAM_MAX_RETRIES == 0U
#error "LOADER_JAM_MAX_RETRIES must allow at least one recovery"
#endif

/* [PID-摩擦轮速度] 误差单位 rad/s，输出为 C620 电流命令；支持机型 profile 覆盖。 */
#ifndef FRICTION_SPEED_KP
#define FRICTION_SPEED_KP       47.74648f /* 等价 5 command/rpm */
#endif
#ifndef FRICTION_SPEED_KI
#define FRICTION_SPEED_KI       0.0f     /* 当前关闭；只在确认稳定静差后小步增加 */
#endif
#ifndef FRICTION_SPEED_KD
#define FRICTION_SPEED_KD       0.0f     /* 当前关闭，避免放大测速噪声 */
#endif
#ifndef FRICTION_SPEED_MAX_OUT
#define FRICTION_SPEED_MAX_OUT  8000.0f  /* [保护] 约为 C620 合法命令范围的 49% */
#endif

/* [PID-供料速度] 电机侧 deg/s -> C610 电流命令；降低 PI 增益以缓和实测齿隙振荡，保留摩擦补偿。 */
#define LOADER_SPEED_KP         2.2f      /* 等价 13.2 command/rpm */
#define LOADER_SPEED_KI         8.0f      /* 按 dt 秒积分，Ti=Kp/Ki≈0.275 s；待实板复验 */
#define LOADER_SPEED_KD         0.0f      /* 当前关闭 */
#ifndef LOADER_SPEED_MAX_OUT
#define LOADER_SPEED_MAX_OUT    4000.0f   /* [保护] C610 最大命令的 40% */
#endif
#ifndef LOADER_SPEED_I_MAX
#define LOADER_SPEED_I_MAX      1200.0f   /* [保护] 速度积分上限，取总输出限幅的 30% */
#endif

/* [PID-供料位置外环] 电机侧 deg -> deg/s，只用于单发；一阶近似 tau≈83 ms，齿隙稳定性与完成时间待实板复验。 */
#define LOADER_ANGLE_KP         12.0f
#define LOADER_ANGLE_KI         0.0f
#define LOADER_ANGLE_KD         0.0f
#define LOADER_ANGLE_MAX_OUT    9000.0f /* [保护] deg/s；电机 1500 rpm / 输出轴 41.7 rpm */

/* [固定] 摩擦轮只跑速度环；供料单发跑角度->速度串级，连发只跑速度环。 */
#define FRICTION_INIT_LOOP               SPEED_LOOP
#define FRICTION_RUN_LOOP_STOP           SPEED_LOOP
#define FRICTION_RUN_LOOP_ON             SPEED_LOOP
#define LOADER_INIT_LOOP                 SPEED_LOOP
#define LOADER_RUN_LOOP_STOP             SPEED_LOOP
#define LOADER_RUN_LOOP_SINGLE           ANGLE_LOOP
#define LOADER_RUN_LOOP_CONTINUOUS       SPEED_LOOP

#endif /* ROBOT_CONFIG_H */
