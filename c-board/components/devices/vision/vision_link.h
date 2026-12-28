/**
 * @file vision_link.h
 * @brief 视觉链路：串口收发、帧调度与链路健康
 * @date 2026-09-11
 * @note 协议基线见 docs/vision/vision_protocol.md
 *
 * 职责边界：
 * - 本模块只负责"把姿态发出去、把目标收回来"，不做弹道解算、不做云台控制。
 * - 遥测发送掛在 20 ms 控制周期；目标接收由 5 ms 电机任务的
 *   USARTDispatchPending() 驱动回调，与现有遥控/裁判驱动一致。
 * - 视觉离线是降级条件而非停机条件，由应用层决定云台行为。
 */

#ifndef RM_VISION_LINK_H
#define RM_VISION_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "main.h"
#include "vision_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 相邻两帧目标到达间隔上限；超时判定视觉离线。 */
#define RM_VISION_LINK_DEFAULT_TIMEOUT_MS 250U

/** 启动宽限：上位机与机器人分开上电，需给视觉栈留出启动时间。 */
#define RM_VISION_LINK_DEFAULT_GRACE_MS 3000U

/** 导航速度帧新鲜度上限；超过后 C 板必须退出 NAV 接管。 */
#define RM_VISION_LINK_NAV_TIMEOUT_MS 100U

typedef struct {
    UART_HandleTypeDef *uart;
    /** 无有效目标帧超过该时间判定离线。0 使用默认值。 */
    uint32_t timeout_ms;
    /** 启动宽限，避免上位机未启动就报离线。0 使用默认值。 */
    uint32_t initial_grace_ms;
} RmVisionLinkConfig;

/**
 * @brief 注册串口端点与健康守护。
 * @note 必须在单线程启动阶段调用，且需在 USARTConfigureDispatch() 之后。
 * @return true 注册成功
 */
bool RmVisionLink_Init(const RmVisionLinkConfig *config);

/**
 * @brief 向上位机发送一帧遥测（姿态 + 模式标志）。
 *
 * 速率由调用方（20 ms 控制任务）决定。串口忙时丢弃本帧而不阻塞，
 * 与调参遥测的策略一致。
 *
 * @param now_ms    当前单调毫秒
 * @param yaw_deg   云台 IMU 累计 Yaw，deg
 * @param pitch_deg 云台 IMU Pitch，**本车符号（抬头为负）**，deg
 * @param roll_deg  云台 IMU Roll，deg
 */
void RmVisionLink_Update(uint32_t now_ms,
                         float yaw_deg,
                         float pitch_deg,
                         float roll_deg);

/** @brief 自动跟随模式电平，写入遥测 flags 的 AUTO_ALIGN_ENABLE 位。 */
void RmVisionLink_SetAutoAim(bool enabled);

/** @brief 目标颜色，0=红 1=蓝。 */
void RmVisionLink_SetEnemyColor(uint8_t color);

/** @brief 投送速度，m/s。 */
void RmVisionLink_SetPelletSpeed(uint8_t speed_mps);

/**
 * @brief 请求上位机复位跟踪器。
 * @note 一次性脉冲：只在下一帧成功入队的遥测帧置位，随后自动清除；串口忙时保留请求，
 *       避免以 50 Hz 反复复位或因一次发送失败丢失复位请求。
 */
void RmVisionLink_RequestTrackerReset(void);

/**
 * @brief 视觉对端是否在线。
 *
 * 只表示守护窗口内收到了 CRC/长度合法的目标帧，与自动跟随开关、TRACKING
 * 标志和目标浮点值是否可用无关。目标是否能接管云台请使用
 * RmVisionLink_HasTarget()。
 *
 * @note 视觉离线不是停机条件，调用方据此退回手动控制。
 */
bool RmVisionLink_IsOnline(void);

/**
 * @brief 取最近一帧发给上位机的遥测副本，用于诊断。
 * @return true 曾发出过至少一帧；false 时 out 不变
 */
bool RmVisionLink_GetTelemetry(RmVisionTelemetry *out);

/**
 * @brief 是否可以把视觉目标用于云台控制。
 *
 * 链路在线、感知包年龄不超过配置 timeout_ms、自动跟随已开启、
 * 跟踪器 TRACKING=1、浮点状态有限时才为真，否则退回手动控制。
 */
bool RmVisionLink_HasTarget(void);

/** Age of the latest CRC/length-valid perception packet (0xA5), in ms.
 * NAV heartbeats never refresh this clock. UINT32_MAX means no packet yet.
 * Age uses wrap-safe uint32_t subtraction, independently of link health. */
uint32_t RmVisionLink_TargetAgeMs(uint32_t now_ms);

/** Inclusive perception-age check; false until the first perception packet. */
bool RmVisionLink_TargetIsFresh(uint32_t now_ms, uint32_t max_age_ms);

/**
 * @brief 取最近一帧自动跟随开启时接收的有限值目标副本。
 * @note TRACKING=0 的帧也会保留，但调用方必须先检查 RmVisionLink_HasTarget()。
 */
bool RmVisionLink_GetTarget(RmVisionTarget *out);

/**
 * @brief 取最近一帧仍在新鲜窗口内的导航速度。
 *
 * 只有收到过 0xA6 帧、该帧浮点值有限、且距 now_ms 不超过
 * RM_VISION_LINK_NAV_TIMEOUT_MS 时才返回 true。调用方还必须叠加
 * 遥控开关、摇杆接管与安全状态，不能仅凭本函数决定底盘输出。
 */
bool RmVisionLink_GetNav(RmVisionNav *out, uint32_t now_ms);

/** @brief 当前 C 板是否已接受 NAV 接管；写入遥测 NAV_ACTIVE 标志。 */
void RmVisionLink_SetNavActive(bool active);

/** @brief 视觉链路统计，供诊断/遥测。 */
typedef struct {
    uint32_t rx_frames;        /* 通过 CRC 与长度校验的目标+导航帧 */
    uint32_t crc_errors;       /* CRC 失败次数 */
    uint32_t format_errors;    /* 帧头对但长度不符的次数 */
    uint32_t resync_bytes;     /* 重同步丢弃的字节数 */
    uint32_t rejected_not_armed;  /* 自动跟随未开启时丢弃的目标帧 */
    uint32_t rejected_nonfinite;  /* 含 NaN/Inf 被丢弃的目标帧 */
    uint32_t tx_frames;        /* 成功发出的遥测帧 */
    uint32_t tx_dropped;       /* 串口忙或姿态非有限而丢弃的遥测帧 */
    uint32_t target_frames;    /* 判定为可用的目标帧 */
    uint32_t nav_frames;       /* 通过校验且浮点有限的导航速度帧 */
    uint32_t nav_nonfinite;    /* 含 NaN/Inf 被丢弃的导航速度帧 */
    uint8_t last_target_id;
    uint8_t last_panels_num;
} RmVisionLinkStats;

bool RmVisionLink_GetStats(RmVisionLinkStats *out);

#ifdef __cplusplus
}
#endif

#endif /* RM_VISION_LINK_H */
