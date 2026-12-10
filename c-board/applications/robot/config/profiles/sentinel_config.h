/**
 * @file sentinel_config.h
 * @brief 哨兵机器人专用配置覆盖
 *
 * 本文件仅在 ROBOT_PROFILE_SENTINEL=1 时由 robot_config.h 引入。
 * 第一阶段只抽象模式、目标和火控策略，不改变已有电机控制算法。
 *
 * 所有未在此覆盖的参数沿用 robot_config.h 的通用默认值（步兵），
 * 后续根据哨兵实板逐步迁移。
 */

#ifndef PROFILE_SENTINEL_CONFIG_H
#define PROFILE_SENTINEL_CONFIG_H

/*============================================================================
 * 哨兵模式与功能开关
 *============================================================================*/

/* [核心-安全] 视觉自瞄总开关。第一版必须开启，否则哨兵不具备自主瞄准能力。 */
#define SENTINEL_AUTO_AIM_ENABLED 1U

/* [核心-安全] 视觉自动开火总开关。
 * 首阶段 M1-M3 必须为 0：自动开火必须经过独立安全许可和实板验收后才能打开。
 * 遥控手动开火不受此开关影响。 */
#define SENTINEL_AUTO_FIRE_ENABLED 0U

/* [核心-联锁] 哨兵目标策略模式。
 * 0 = 仅敌方目标，1 = 所有已跟踪目标（调试用）。
 * 正式比赛必须为 0。 */
#define SENTINEL_TARGET_POLICY_ENEMY_ONLY 0U
#define SENTINEL_TARGET_POLICY_ALL        1U
#define SENTINEL_TARGET_POLICY            SENTINEL_TARGET_POLICY_ENEMY_ONLY

/* [派生] 哨兵目标策略参数 */
#define SENTINEL_TARGET_SWITCH_LOCK_FRAMES  3U    /* 连续 N 帧同一目标才允许切换 */
#define SENTINEL_TARGET_HOLD_TIMEOUT_MS     250U  /* 目标短暂丢失后的角度保持时间 */
#define SENTINEL_TARGET_MIN_DISTANCE_M      0.5f  /* 目标最小距离，过近不安全 */
#define SENTINEL_TARGET_MAX_DISTANCE_M      10.0f /* 目标最大距离，过远无效 */
#define SENTINEL_TARGET_MIN_ARMORS_NUM      2U    /* 最小装甲板数量 */
#define SENTINEL_TARGET_MAX_ARMORS_NUM      4U    /* 最大装甲板数量 */

/*============================================================================
 * 哨兵 UART 硬件映射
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

/* [核心-联锁] 哨兵是否必须接入裁判系统。
 * C 板暂无独立裁判串口，保持为 0。
 * 硬件就绪后改为 1。 */
#define SENTINEL_REQUIRE_REFEREE 0U

/* [派生] 无裁判时的回退弹速 (m/s)，M3-M4 过渡期使用 */
#define SENTINEL_FALLBACK_BULLET_SPEED_MPS 15.0f

/* [保护] 裁判数据过期时间 (ms)，超过则颜色/弹速/热量全部回退安全值 */
#define SENTINEL_REFEREE_STALE_MS 500U

/* [保护] 裁判热量安全阈值（比例），达到上限 95% 后禁止自动开火 */
#define SENTINEL_HEAT_STOP_RATIO 0.95f

/*============================================================================
 * 火控授权门控参数（M4）
 *============================================================================*/

/* [火控] 云台瞄准误差阈值 (°)，低于此值认为已瞄准 */
#define SENTINEL_FA_GIMBAL_YAW_ERROR_DEG   2.0f
#define SENTINEL_FA_GIMBAL_PITCH_ERROR_DEG 2.0f

/* [火控] 目标过期时间 (ms)，超过则认为目标已丢失 */
#define SENTINEL_FA_TARGET_STALE_MS 200U

/*============================================================================
 * 哨兵云台参数覆盖
 *
 * 基于 2026-12-01 实车 -10°~+10° 往返静态扫描标定：
 *   - 水平位 (0°) 中心平衡力矩约 -4250（重力前馈 K_g = -4300）
 *   - 角度相关弹性刚度（线束/弹簧）斜率约 +300~350 / deg（取保守值 K_s = +300）
 *   - 上限 9000（PITCH_SPEED_MAX_OUT 15000 + 9000 = 24000 <= 30000 安全限幅）
 * 上电后仍可用 USART6 命令 PF <k_g> [horizontal_deg [k_s]] 在线微调。
 *============================================================================*/

#define PITCH_GRAVITY_FF_K             (-4300.0f)
#define PITCH_SPRING_FF_K              (280.0f)
#define PITCH_GRAVITY_FF_MAX           9000.0f
#define PITCH_GRAVITY_HORIZONTAL_DEG   0.0f

/* 2026-12-01 全限幅 (-18°~+16° 34°大跨度零振荡) + +-8° 视觉回锁 120~160ms 标定 */
#define PITCH_ANGLE_KP                 70.0f
#define PITCH_ANGLE_KI                 0.0f
#define PITCH_ANGLE_KD                 0.50f
#define PITCH_SPEED_KP                 80.0f
#define PITCH_SPEED_KI                 90.0f
#define PITCH_SPEED_KD                 0.0f

/* 2026-12-01 +-15°/+-30° 阶跃标定（0.28~0.44s 到位、超调 <=0.4°、gstd 0.4~0.5） */
#define YAW_ANGLE_KP                   20.0f
#define YAW_ANGLE_KI                   0.0f
#define YAW_ANGLE_KD                   0.70f
#define YAW_SPEED_KP                   160.0f
#define YAW_SPEED_KI                   12.0f
#define YAW_SPEED_KD                   0.0f

/* 60 Hz 相机下视觉端到端延迟补偿默认值 (ms)，可用串口 VD <ms> 在线精调 */
#define VISION_LATENCY_COMP_MS         35U

/* [派生] 哨兵云台 Yaw 运动范围 = 无限旋转（无硬限位） */
/* 步兵的 GIMBAL_YAW_MAX_SPEED_DEG_S 等沿用默认值 */

/*============================================================================
 * NAV 坐标约定
 *============================================================================*/

/*
 * 哨兵 Mid-360 倒装在云台上，0xA6 速度按云台水平系下发；C 板负责按
 * yaw_offset_rad 旋转到底盘车体系。步兵保持 robot_config.h 的默认 0。
 *
 * 2026-12-02 架空实测确认：本车底盘运动学内部 (vx, vy) 与物理 (左, 前)
 * 整体相差 180°（手动前推与左推均与 0xA6 正值相反）；在 NAV 边界取反，
 * 不改动手动遥控与现有底盘逆解。
 */
#define ROBOT_NAV_CMD_IN_GIMBAL_FRAME 1U
#define ROBOT_NAV_VX_SIGN             (-1.0f)
#define ROBOT_NAV_VY_SIGN             (-1.0f)

/*
 * 哨兵底盘低速跟速优化（2026-12-02 实测 0.05 m/s 不转）：
 * C620 电调内部自带高频 FOC 电流环；原外挂纯 P 电流环(Kp=0.35, Ki=0)
 * 将速度输出衰减到 0.26x，叠加小积分(Ki=2.29, I_max=1000)导致低速静摩擦
 * 无法克服。哨兵改为直接速度环：Kp=80 与原有效刚度(229*0.26≈60)相近，
 * Ki=60 / I_max=4000 保证 0.05 m/s 低速进近零静差且可平稳克服静摩擦。
 */
#define CHASSIS_CLOSE_LOOP_TYPE       SPEED_LOOP
#define CHASSIS_SPEED_KP              80.0f
#define CHASSIS_SPEED_KI              60.0f
#define CHASSIS_SPEED_I_MAX           4000.0f

/*============================================================================
 * 编译期互斥检查
 *============================================================================*/

#if SENTINEL_AUTO_FIRE_ENABLED && !SENTINEL_AUTO_AIM_ENABLED
#error "SENTINEL_AUTO_FIRE_ENABLED requires SENTINEL_AUTO_AIM_ENABLED"
#endif

#if SENTINEL_REQUIRE_REFEREE && (REFEREE_ENABLE == 0U)
#error "SENTINEL_REQUIRE_REFEREE requires REFEREE_ENABLE=1"
#endif

#endif /* PROFILE_SENTINEL_CONFIG_H */