/**
 * @file vision_link.c
 * @brief 视觉链路实现
 * @date 2026-09-11
 *
 * 并发模型（与仓库其余部分一致，不使用 RTOS IPC）：
 * - 目标帧写入发生在 5 ms 电机任务（USARTDispatchPending -> 回调）；
 * - 遥测帧发送发生在 20 ms 控制任务；
 * - 诊断任务只读。
 * 共享状态一律用 RmCritical_Enter/Exit 做快照，无锁无阻塞。
 */

#include "vision_link.h"

#include <string.h>

#include "bsp_usart.h"
#include "daemon.h"
#include "rm_critical.h"
#include "rm_time.h"
#include "vision_link_state.h"

/*============================================================================
 * 模块状态（固定静态存储，无堆）
 *============================================================================*/
static USARTInstance *vision_usart;
static DaemonInstance *vision_daemon;

static RmVisionRxStream rx_stream;

/** 最近一帧目标、导航速度与遥测快照，跨任务读取须经临界区。 */
static RmVisionTarget latest_target;
static RmVisionNav latest_nav;
static RmVisionTelemetry latest_telemetry;
static bool telemetry_valid;
static bool nav_valid;
static uint32_t nav_rx_ms;
static uint32_t last_target_rx_ms;
static bool target_rx_valid;
static uint32_t target_timeout_ms;
static bool nav_active;
static RmVisionLinkState link_state;

/** 发送侧状态（仅 20 ms 控制任务访问）。 */
static uint16_t tx_seq;
static bool tracker_reset_pulse;
static uint8_t rival_color;
static uint8_t pellet_speed;

static RmVisionLinkStats link_stats;

/** 目标帧缓冲必须常驻：DMA 发送期间源缓冲不可失效。 */
static uint8_t tx_frame[RM_VISION_TELEMETRY_FRAME_LEN];

/*============================================================================
 * 接收：由 5 ms 电机任务的 USARTDispatchPending() 驱动
 *============================================================================*/
static void Vision_RxCallback(void)
{
    RmVisionTarget decoded_target;
    RmVisionNav decoded_nav;
    RmCriticalState state;
    uint8_t rx_mask;
    bool accepted = false;
    bool armed;
    bool finite;
    bool tracking;

    /* A failed daemon registration may leave an endpoint owned when DMA
     * cannot be aborted.  Keep that endpoint quiet instead of treating a
     * half-initialized link as a live telemetry channel. */
    if (vision_usart == NULL || vision_daemon == NULL ||
        vision_usart->recv_len == 0U) {
        return;
    }

    /* 回调期间 recv_buff 不会被 DMA 复用，可原地读取。 */
    rx_mask = RmVisionRx_PushFrames(&rx_stream,
                                    vision_usart->recv_buff,
                                    vision_usart->recv_len,
                                    &decoded_target,
                                    &decoded_nav);

    /* 统计无条件同步：即使本批无有效帧也要反映错误计数。 */
    state = RmCritical_Enter();
    link_stats.crc_errors = rx_stream.crc_errors;
    link_stats.format_errors = rx_stream.format_errors;
    link_stats.resync_bytes = rx_stream.resync_bytes;
    link_stats.rx_frames = rx_stream.accepted_frames;
    RmCritical_Exit(state);

    if (rx_mask == 0U) {
        return;
    }

    /*
     * 任何 CRC/长度有效的帧（目标或导航）都喂守护：链路在线与自动跟随开关、
     * TRACKING 分离。目标或导航暂时缺失时也能在诊断里看到视觉在线。
     */
    DaemonReload(vision_daemon);

    /*
     * 自动跟随开关与目标写入必须在同一个临界区内判定，否则会出现竞态：
     * 控制任务刚关闭自动跟随、本回调却已通过检查并写入可用目标，
     * 结果自动跟随关闭后云台仍被视觉接管。
     *
     * 安全关键：自动跟随未开启时一律不接受目标（§7.2 硬约束）。
     * 导航速度帧与自动跟随开关无关，但仍要求浮点有限；是否接管由
     * NavCommand 状态机叠加遥控与安全条件决定。
     */
    state = RmCritical_Enter();
    armed = link_state.auto_align_enabled;
    if ((rx_mask & RM_VISION_RX_TARGET) != 0U) {
        last_target_rx_ms = RmTime_NowMs();
        target_rx_valid = true;
        finite = RmVisionTarget_HasFiniteState(&decoded_target);
        tracking = (decoded_target.flags & RM_VISION_TARGET_FLAG_TRACKING) != 0U;
        RmVisionLinkState_ConsumeFrame(&link_state, finite, tracking);
        if (!armed) {
            link_stats.rejected_not_armed++;
        } else if (!finite) {
            /* 失效关闭：绝不把 NaN/Inf 传到云台。 */
            link_stats.rejected_nonfinite++;
        } else {
            latest_target = decoded_target;
            accepted = true;
        }
    }

    if ((rx_mask & RM_VISION_RX_NAV) != 0U) {
        if (!RmVisionNav_HasFiniteState(&decoded_nav)) {
            link_stats.nav_nonfinite++;
        } else {
            latest_nav = decoded_nav;
            nav_rx_ms = RmTime_NowMs();
            nav_valid = true;
            link_stats.nav_frames++;
        }
    }

    if (accepted && RmVisionLinkState_HasTarget(&link_state)) {
        link_stats.target_frames++;
        link_stats.last_target_id =
            RmVisionTarget_GetTargetId(&decoded_target);
        link_stats.last_panels_num =
            RmVisionTarget_GetPanelsNum(&decoded_target);
    }
    RmCritical_Exit(state);
}

/**
 * @brief 守护离线回调：只清目标可用性，不停机。
 *
 * 与裁判/遥控的离线回调不同，此处**不**重启串口接收——视觉掉线是降级条件，
 * 云台退回手动即可，底盘与投送完全不受影响。
 */
static void Vision_LostCallback(void *owner)
{
    RmCriticalState state;

    (void)owner;

    state = RmCritical_Enter();
    RmVisionLinkState_OnPeerLost(&link_state);
    nav_valid = false;
    nav_active = false;
    RmCritical_Exit(state);
}

/*============================================================================
 * 发送：由 20 ms 控制任务调用
 *============================================================================*/
void RmVisionLink_Update(uint32_t now_ms,
                         float yaw_deg,
                         float pitch_deg,
                         float roll_deg)
{
    RmVisionTelemetry telemetry;
    RmCriticalState state;
    bool auto_align;
    bool nav_engaged;

    (void)now_ms;

    if (vision_usart == NULL || vision_daemon == NULL) {
        return;
    }

    state = RmCritical_Enter();
    auto_align = link_state.auto_align_enabled;
    nav_engaged = nav_active;
    RmCritical_Exit(state);

    memset(&telemetry, 0, sizeof(telemetry));
    telemetry.seq = tx_seq;
    telemetry.pellet_speed = pellet_speed;
    telemetry.yaw = yaw_deg;
    /* 内部 IMU（抬头为负）转历史线上约定（抬头为正）；ROS TF 用 -wire_pitch。 */
    telemetry.pitch = RmVision_PitchImuToWire(pitch_deg);
    telemetry.roll = roll_deg;

    if ((rival_color & 0x1U) != 0U) {
        telemetry.flags |= RM_VISION_TELEM_FLAG_RIVAL_COLOR;
    }
    if (auto_align) {
        telemetry.flags |= RM_VISION_TELEM_FLAG_AUTO_ALIGN_ENABLE;
    }
    if (nav_engaged) {
        telemetry.flags |= RM_VISION_TELEM_FLAG_NAV_ACTIVE;
    }
    if (tracker_reset_pulse) {
        telemetry.flags |= RM_VISION_TELEM_FLAG_RESET_TRACKER;
    }

    /* INS_Read() reports snapshot availability, not numerical validity.  Do
     * not put a NaN/Inf attitude on the wire if the estimator has diverged;
     * dropping this telemetry frame is safer than publishing an invalid
     * pose to the upper computer. */
    if (!RmVisionTelemetry_HasFiniteAngles(&telemetry)) {
        state = RmCritical_Enter();
        link_stats.tx_dropped++;
        RmCritical_Exit(state);
        return;
    }

    if (RmVision_EncodeTelemetry(&telemetry, tx_frame, sizeof(tx_frame)) == 0U) {
        return;
    }

    /* 串口忙时丢弃本帧，绝不阻塞 20 ms 控制周期。 */
    if (USARTIsReady(vision_usart) == 0U ||
        USARTSend(vision_usart, tx_frame, RM_VISION_TELEMETRY_FRAME_LEN,
                  USART_TRANSFER_DMA) == 0U) {
        state = RmCritical_Enter();
        link_stats.tx_dropped++;
        RmCritical_Exit(state);
        return;
    }

    /* 只有真正入队的帧才消费一次性脉冲；串口忙或姿态非法时保留请求，
     * 避免上位机永远收不到 RESET_TRACKER。 */
    tracker_reset_pulse = false;
    tx_seq++;
    state = RmCritical_Enter();
    link_stats.tx_frames++;
    latest_telemetry = telemetry;
    telemetry_valid = true;
    RmCritical_Exit(state);
}

/*============================================================================
 * 初始化
 *============================================================================*/
bool RmVisionLink_Init(const RmVisionLinkConfig *config)
{
    USART_Init_Config_s usart_conf = {0};
    DaemonConfig daemon_conf = {0};

    if (config == NULL || config->uart == NULL) {
        return false;
    }
    if (vision_usart != NULL || vision_daemon != NULL) {
        return false;
    }

    /* CRC 表必须在任何收发之前构建，避免首次调用落在任务/中断上下文。 */
    RmVision_Init();
    RmVisionRx_Reset(&rx_stream);

    usart_conf.module_callback = Vision_RxCallback;
    usart_conf.usart_handle = config->uart;
    usart_conf.recv_buff_size = RM_VISION_TARGET_FRAME_LEN;

    vision_usart = USARTRegister(&usart_conf);
    if (vision_usart == NULL) {
        return false;
    }

    daemon_conf.timeout_ms = (config->timeout_ms != 0U)
                                 ? config->timeout_ms
                                 : RM_VISION_LINK_DEFAULT_TIMEOUT_MS;
    daemon_conf.initial_grace_ms = (config->initial_grace_ms != 0U)
                                       ? config->initial_grace_ms
                                       : RM_VISION_LINK_DEFAULT_GRACE_MS;
    daemon_conf.callback = Vision_LostCallback;
    daemon_conf.owner = NULL;

    vision_daemon = DaemonRegister(&daemon_conf);
    if (vision_daemon == NULL) {
        /* USARTRegister() starts DMA immediately; do not leak that endpoint
         * when the health registry is already full or rejects the config. */
        if (USARTUnregister(vision_usart)) {
            vision_usart = NULL;
        }
        return false;
    }

    memset(&link_stats, 0, sizeof(link_stats));
    memset(&latest_target, 0, sizeof(latest_target));
    memset(&latest_nav, 0, sizeof(latest_nav));
    memset(&latest_telemetry, 0, sizeof(latest_telemetry));
    RmVisionLinkState_Reset(&link_state);
    telemetry_valid = false;
    nav_valid = false;
    nav_rx_ms = 0U;
    last_target_rx_ms = 0U;
    target_rx_valid = false;
    target_timeout_ms = daemon_conf.timeout_ms;
    nav_active = false;
    tx_seq = 0U;
    tracker_reset_pulse = false;
    rival_color = 0U;
    pellet_speed = 0U;

    return true;
}

/*============================================================================
 * 设置接口
 *============================================================================*/
void RmVisionLink_SetAutoAim(bool enabled)
{
    RmCriticalState state;

    state = RmCritical_Enter();
    RmVisionLinkState_SetAutoAim(&link_state, enabled);
    RmCritical_Exit(state);
}

void RmVisionLink_SetEnemyColor(uint8_t color)
{
    rival_color = (uint8_t)(color & 0x1U);
}

void RmVisionLink_SetPelletSpeed(uint8_t speed_mps)
{
    pellet_speed = speed_mps;
}

void RmVisionLink_RequestTrackerReset(void)
{
    tracker_reset_pulse = true;
}

/*============================================================================
 * 状态查询
 *============================================================================*/
bool RmVisionLink_IsOnline(void)
{
    RmCriticalState state;
    bool peer_online;

    if (vision_daemon == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    peer_online = RmVisionLinkState_IsOnline(&link_state);
    RmCritical_Exit(state);

    /* 在线只回答“合法帧是否仍在到达”，不要求自动跟随开启或 TRACKING。 */
    return peer_online && DaemonIsOnline(vision_daemon);
}

bool RmVisionLink_GetTelemetry(RmVisionTelemetry *out)
{
    RmCriticalState state;
    bool valid;

    if (out == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    valid = telemetry_valid;
    if (valid) {
        *out = latest_telemetry;
    }
    RmCritical_Exit(state);

    return valid;
}

bool RmVisionLink_HasTarget(void)
{
    RmCriticalState state;
    bool usable;

    if (vision_daemon == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    usable = RmVisionLinkState_HasTarget(&link_state) && target_rx_valid &&
             (uint32_t)(RmTime_NowMs() - last_target_rx_ms) <= target_timeout_ms;
    RmCritical_Exit(state);

    return usable && DaemonIsOnline(vision_daemon);
}

uint32_t RmVisionLink_TargetAgeMs(uint32_t now_ms)
{
    RmCriticalState state = RmCritical_Enter();
    uint32_t age_ms = target_rx_valid
        ? (uint32_t)(now_ms - last_target_rx_ms) : UINT32_MAX;
    RmCritical_Exit(state);
    return age_ms;
}

bool RmVisionLink_TargetIsFresh(uint32_t now_ms, uint32_t max_age_ms)
{
    uint32_t age_ms = RmVisionLink_TargetAgeMs(now_ms);
    return age_ms != UINT32_MAX && age_ms <= max_age_ms;
}

bool RmVisionLink_GetTarget(RmVisionTarget *out)
{
    RmCriticalState state;
    bool valid;

    if (out == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    valid = RmVisionLinkState_HasValidTarget(&link_state) && target_rx_valid &&
            (uint32_t)(RmTime_NowMs() - last_target_rx_ms) <= target_timeout_ms;
    if (valid) {
        *out = latest_target;
    }
    RmCritical_Exit(state);

    return valid;
}

bool RmVisionLink_GetNav(RmVisionNav *out, uint32_t now_ms)
{
    RmCriticalState state;
    bool fresh;

    if (out == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    fresh = nav_valid &&
            ((uint32_t)(now_ms - nav_rx_ms) <= RM_VISION_LINK_NAV_TIMEOUT_MS);
    if (fresh) {
        *out = latest_nav;
    }
    RmCritical_Exit(state);

    return fresh;
}

void RmVisionLink_SetNavActive(bool active)
{
    RmCriticalState state;

    state = RmCritical_Enter();
    nav_active = active;
    RmCritical_Exit(state);
}

bool RmVisionLink_GetStats(RmVisionLinkStats *out)
{
    RmCriticalState state;

    if (out == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    *out = link_stats;
    RmCritical_Exit(state);
    return true;
}
