/**
 * @file sentinel_config.h
 * @brief Sentry 机器人专用配置覆盖
 *
 * 本文件仅在 ROBOT_PROFILE_SENTINEL=1 时由 robot_config.h 引入。
 * 第一阶段只抽象模式、目标和输出控制策略，不改变已有电机控制算法。
 *
 * 所有未在此覆盖的参数沿用 robot_config.h 的通用默认值（标准车），
 * 后续根据 Sentry 实板逐步迁移。
 */

#ifndef PROFILE_SENTINEL_CONFIG_H
#define PROFILE_SENTINEL_CONFIG_H

/*============================================================================
 * Sentry 模式与功能开关
 *============================================================================*/

/* [核心-安全] 视觉自动跟随总开关。第一版必须开启，否则 Sentry 不具备自主跟随能力。 */
#define SENTINEL_AUTO_ALIGN_ENABLED 1U

/* [核心-安全] 视觉自动投送体输出总开关。
 * 首阶段 M1-M3 必须为 0：自动投送体输出必须经过独立安全许可和实板验收后才能打开。
 * 遥控手动投送体输出不受此开关影响。 */
#define SENTINEL_AUTO_DELIVER_ENABLED 0U

/* [核心-联锁] Sentry 目标策略模式。
 * 0 = 仅视觉目标，1 = 所有已跟踪目标（调试用）。
 * 正式比赛必须为 0。 */
#define SENTINEL_TARGET_POLICY_RIVAL_ONLY 0U
#define SENTINEL_TARGET_POLICY_ALL        1U
#define SENTINEL_TARGET_POLICY            SENTINEL_TARGET_POLICY_RIVAL_ONLY

/* [派生] Sentry 目标策略参数
 * 上位机 armor_tracker 已做连续帧 EKF 锁定（tracking_thres=1，3帧一致），
 * 下位机不再二次累加多帧等待，避免画面边缘刚进入时多出 50ms 死区延迟。 */
#define SENTINEL_TARGET_SWITCH_LOCK_FRAMES  1U    /* 1=上位机确认 tracking 后立即接管 */
#define SENTINEL_TARGET_HOLD_TIMEOUT_MS     250U  /* 目标短暂丢失后的角度保持时间 */
#define SENTINEL_TARGET_MIN_DISTANCE_M      0.5f  /* 目标最小距离，过近不安全 */
#define SENTINEL_TARGET_MAX_DISTANCE_M      10.0f /* 目标最大距离，过远无效 */
#define SENTINEL_TARGET_MIN_PANELS_NUM      2U    /* 最小目标板数量 */
#define SENTINEL_TARGET_MAX_PANELS_NUM      4U    /* 最大目标板数量 */

/*============================================================================
 * Sentry UART 硬件映射
 *
 * C 板仅物理引出 2 个串口，当前：
 *   USART1    视觉链路, 921600 8N1
 *   USART3    遥控器,   100000 9E1
 *   USART6    调试/遥测, 115200 8N1
 *
 * 裁判系统暂无独立串口可用，后续扩展板/转接板就绪后再分配。
 * 届时在此覆盖 REFEREE_ENABLE=1 和 REFEREE_UART=huartX。
 *
 * 端口分配方案（待硬件就绪）：
 *   USART1    视觉链路, 921600 8N1
 *   USARTx    裁判系统, 115200 8N1（独立端口，不与视觉冲突）
 *   USART3    遥控器,   100000 9E1
 *   USART6    调试/遥测, 115200 8N1
 *============================================================================*/

/* [核心-调试] 54-float JustFloat 每帧 220 B；30 ms 周期约 7333 B/s，
 * 占 115200 8N1 带宽约 63.6%，为 Horco USB-CDC 双向命令收发留出余量。 */
#define ROBOT_TUNING_TASK_PERIOD_MS 30U

/* [核心-联锁] Sentry 是否必须接入裁判系统。
 * C 板暂无独立裁判串口，保持为 0。
 * 硬件就绪后改为 1。 */
#define SENTINEL_REQUIRE_REFEREE 0U

/* [标定] 60 mm 摩擦轮 @ 7000 rpm（轮缘 21.99 m/s），CAD 枪口距 Pitch 轴
 * 194.8 mm（约 195 mm）；无有效裁判弹速时暂用 3 m 等效 19.8 m/s，待实弹复验。 */
#define SENTINEL_FALLBACK_PELLET_SPEED_MPS 19.8f

/* 实弹试射默认开启，无需在线命令；BC 0 可关闭，BC 1 [speed [drag_k]] 可调整。
 * 不指定在线弹速时优先使用有效裁判弹速，否则使用上述回退值。 */
#ifndef VISION_BALLISTIC_COMP_ENABLE
#define VISION_BALLISTIC_COMP_ENABLE   1U
#endif
#ifndef VISION_BALLISTIC_DEFAULT_SPEED_MPS
#define VISION_BALLISTIC_DEFAULT_SPEED_MPS SENTINEL_FALLBACK_PELLET_SPEED_MPS
#endif
#ifndef VISION_BALLISTIC_AIR_DRAG_K
#define VISION_BALLISTIC_AIR_DRAG_K     0.025f
#endif
#ifndef VISION_BALLISTIC_MAX_COMP_DEG
#define VISION_BALLISTIC_MAX_COMP_DEG   15.0f
#endif

/* [保护] 裁判数据过期时间 (ms)，超过则颜色/投送体初速/热量全部回退安全值 */
#define SENTINEL_REFEREE_STALE_MS 500U

/* [保护] 裁判热量安全阈值（比例），达到上限 95% 后禁止自动投送体输出 */
#define SENTINEL_HEAT_STOP_RATIO 0.95f

/*============================================================================
 * 输出授权门控参数（M4）
 *============================================================================*/

/* [输出授权] 云台跟随误差阈值 (°)，低于此值认为已跟随 */
#define SENTINEL_FA_GIMBAL_YAW_ERROR_DEG   2.0f
#define SENTINEL_FA_GIMBAL_PITCH_ERROR_DEG 2.0f

/* [输出授权] 目标过期时间 (ms)，超过则认为目标已丢失 */
#define SENTINEL_FA_TARGET_STALE_MS 200U

/*============================================================================
 * Sentry 云台参数覆盖
 *
 * 基于 2026-12-01 实车 -10°~+10° 往返静态扫描标定：
 *   - 水平位 (0°) 中心平衡力矩约 -4250（重力前馈 K_g = -4300）
 *   - 角度相关弹性刚度（线束/弹簧）斜率约 +300~350 / deg（取保守值 K_s = +300）
 *   - 上限 9000（PITCH_SPEED_MAX_OUT 15000 + 9000 = 24000 <= 30000 安全限幅）
 * 上电后仍可用 USART6 命令 PF <k_g> [horizontal_deg [k_s]] 在线微调。
 *============================================================================*/

/* 2026-12-15 拆掉雷达后无雷达实测扫描标定（-10°~+15° 残余积分 < 530）：
 *   - 0° 重力力矩由 -4300 降至 -2700，弹性刚度斜率约 +260 / deg
 *   - 拆雷达后 Pitch 惯量减小，同步下调 Pitch PID 至无抖动甜点 */
#define PITCH_GRAVITY_FF_K             (-2700.0f)
#define PITCH_SPRING_FF_K              (260.0f)
#define PITCH_GRAVITY_FF_MAX           9000.0f
#define PITCH_GRAVITY_HORIZONTAL_DEG   0.0f

#define PITCH_ANGLE_KP                 60.0f
#define PITCH_ANGLE_KI                 0.0f
#define PITCH_ANGLE_KD                 0.60f
#define PITCH_SPEED_KP                 55.0f
/* 2026-12-16 无雷达 2D 四角回锁：1.1s 时约 ±1.2° 静摩擦慢收尾，Ki 55→75。
 * 其余 Pitch PID 与重力/弹性前馈保持上述实测值，待实板复验收尾与稳定性。 */
#define PITCH_SPEED_KI                 75.0f
#define PITCH_SPEED_KD                 0.0f

/* 2026-12-15 2.91m 边缘阶跃提速标定（-14°/-17° 纯运动 150~200ms、超调 <=0.14°、gstd 0.51~0.62） */
#define YAW_ANGLE_KP                   32.0f
#define YAW_ANGLE_KI                   0.0f
#define YAW_ANGLE_KD                   0.95f
#define YAW_SPEED_KP                   200.0f
#define YAW_SPEED_KI                   15.0f
#define YAW_SPEED_KD                   0.0f

/* Yaw PID 25000 + 基座旋转前馈余量 5000 <= 30000；新上限待刷写后台架复验。 */
#define YAW_SPEED_MAX_OUT              25000.0f

/* 2026-12-16 无雷达 PG -15.0 实测止于 -13.40°、电流 +11234：
 * 抬头软限位收紧至 -13.0°，留 0.40° 机械余量，避免顶限位堵转。 */
#define GIMBAL_PITCH_MIN_DEG           (-13.0f)
#define GIMBAL_PITCH_MAX_DEG           (16.5f)

/* 2026-12-16 参考推进速率：Yaw 低于最大 828 deg/s，Pitch 取最大 540 deg/s。 */
#define VISION_MAX_RATE_DEG_S          800.0f
#define VISION_MAX_RATE_PITCH_DEG_S    540.0f

/* 世界系目标角速度前瞻；VL 0 可在线关闭全部速度前瞻与帧间外推。 */
#define VISION_TARGET_LEAD_MS          65U
/* VF <0..2>: target angular speed into the speed PID reference. */
#define VISION_SPEED_FF_GAIN           1.0f
/* Loader-to-muzzle delay; applied only while ballistic compensation is on. */
#define VISION_FIRE_MECH_DELAY_MS      35U
#define VISION_LEAD_EXTRAP_ENABLE      1U

/* Stage 2: gimbal_odom TF + aim_at_armor_center=false 同步启用；AS 可在线切换。 */
#ifndef VISION_ANTISPIN_MODE
#define VISION_ANTISPIN_MODE           1U
#endif

/* 2026-12-15 Sentry C 板在云台上水平旋转 180° 重装：在 INS 层绕 Z 轴转回 180° */
#define INS_MOUNT_YAW_DEG              180.0f

/* 2026-12-15 实测使用蓝方灯条目标板（0=红方 1=蓝方） */
#define ROBOT_RIVAL_COLOR              1U

/* 120 Hz Stage-2 Y+10 实测：VD 5 -> 24 ms，超调 1.57 -> 0.16 deg，
 * 稳定时间 360 -> 240 ms；补偿 IMU/目标闭环总延迟，VD 可在线调整。 */
#define VISION_LATENCY_COMP_MS         24U

/* [派生] Sentry 云台 Yaw 运动范围 = 无限旋转（无硬限位） */
/* 标准车的 GIMBAL_YAW_MAX_SPEED_DEG_S 等沿用默认值 */

/*============================================================================
 * NAV 坐标约定
 *============================================================================*/

/*
 * Sentry Mid-360 倒装在云台上，0xA6 速度按云台水平系下发；C 板负责按
 * yaw_offset_rad 旋转到底盘车体系。标准车保持 robot_config.h 的默认 0。
 *
 * 2026-12-02 架空实测确认：本车底盘运动学内部 (vx, vy) 与物理 (左, 前)
 * 整体相差 180°（手动前推与左推均与 0xA6 正值相反）；在 NAV 边界取反，
 * 不改动手动遥控与现有底盘逆解。
 */
#define ROBOT_NAV_CMD_IN_GIMBAL_FRAME 1U
#define ROBOT_NAV_VX_SIGN             (-1.0f)
#define ROBOT_NAV_VY_SIGN             (-1.0f)

/*
 * Sentry 底盘低速跟速优化（2026-12-02 实测 0.05 m/s 不转）：
 * C620 电调内部自带高频 FOC 电流环；原外挂纯 P 电流环(Kp=0.35, Ki=0)
 * 将速度输出衰减到 0.26x，叠加小积分(Ki=2.29, I_max=1000)导致低速静摩擦
 * 无法克服。Sentry 改为直接速度环：Kp=80 与原有效刚度(229*0.26≈60)相近，
 * Ki=60 / I_max=4000 保证 0.05 m/s 低速进近零静差且可平稳克服静摩擦。
 */
#define CHASSIS_CLOSE_LOOP_TYPE       SPEED_LOOP
#define CHASSIS_SPEED_KP              80.0f
#define CHASSIS_SPEED_KI              60.0f
#define CHASSIS_SPEED_I_MAX           4000.0f

/* 手动跟随时，叠加操作者 Yaw 目标角速度的 50% 作为底盘转速前馈。
 * 松杆后前馈归零，继续使用原来的跟随反馈增益和转速上限。
 * 仅在哨兵的手动 FOLLOW 模式生效。 */
#define CHASSIS_MANUAL_FOLLOW_RATE_FF_GAIN 0.5f

/*============================================================================
 * 编译期互斥检查
 *============================================================================*/

#if SENTINEL_AUTO_DELIVER_ENABLED && !SENTINEL_AUTO_ALIGN_ENABLED
#error "SENTINEL_AUTO_DELIVER_ENABLED requires SENTINEL_AUTO_ALIGN_ENABLED"
#endif

#if SENTINEL_REQUIRE_REFEREE && (REFEREE_ENABLE == 0U)
#error "SENTINEL_REQUIRE_REFEREE requires REFEREE_ENABLE=1"
#endif

#endif /* PROFILE_SENTINEL_CONFIG_H */
