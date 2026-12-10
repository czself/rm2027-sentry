#ifndef PITCH_RECOVERY_H
#define PITCH_RECOVERY_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 独立相机云台的低速离限恢复状态机。
 *
 * 用途：云台停在低头机械止挡（IMU 约 +26.7°）且普通使能窗口 |pitch|<=5°
 * 无法覆盖时，由本地操作员显式触发一次受限的抬头运动，把云台送回零位
 * 附近，再由现有角度环基线接管。
 *
 * 默认上电停机；只有触发输入的上升沿才会启动，触发释放后才能再次启动。
 * 该模块不直接操作电机，只输出“速度保持/位姿保持”请求，由 main.c 映射到
 * 独立的恢复输出限制。
 *
 * 可通过 PITCH_RECOVERY_ENABLE=0 整体关闭（CMake: -DCAMERA_PITCH_RECOVERY=OFF）。
 */
#ifndef PITCH_RECOVERY_ENABLE
#define PITCH_RECOVERY_ENABLE 1
#endif

/* 已核实：低头为正，低头止挡约 +26.7°，抬头止挡约 -31.0°。 */
#define PITCH_RECOVERY_ENTRY_MIN_DEG 18.0f
#define PITCH_RECOVERY_ENTRY_MAX_DEG 32.0f
#define PITCH_RECOVERY_ENTRY_MAX_RATE_DPS 5.0f

/*
 * 抬头 = IMU pitch 减小 = 负角速度参考；幅值 2°/s，输出上限 5000
 * （普通速度环 MaxOut 为 8000，GM6020 满量程 30000）。
 * 现场首次运动前必须单独核对本幅值是否足以离限且不过快。
 */
#define PITCH_RECOVERY_SPEED_DPS (-2.0f)
#define PITCH_RECOVERY_OUTPUT_LIMIT 5000.0f

#define PITCH_RECOVERY_HOLD_BAND_DEG 2.0f
#define PITCH_RECOVERY_HOLD_RATE_DPS 1.0f
#define PITCH_RECOVERY_HOLD_CONFIRM_MS 200U
/* 进带后先减速到 0；滑出 ±2° 但未超过该余量时只等待，不反向追回。 */
#define PITCH_RECOVERY_HOLD_EXIT_MARGIN_DEG 1.5f
/* 运行中实测超速即中止（给定 2°/s 的 3 倍）。 */
#define PITCH_RECOVERY_MAX_RATE_DPS 6.0f

/* 只读实测：IMU +26.71° 时编码器约 49.00°，-31.01° 时约 104.63°。
 * 抬头时编码器增大，比值约 0.96；窗口放宽到 0.5..1.5 只做方向/比例核对。 */
#define PITCH_RECOVERY_ENCODER_RATIO_MIN 0.5f
#define PITCH_RECOVERY_ENCODER_RATIO_MAX 1.5f
#define PITCH_RECOVERY_PROGRESS_WINDOW_MS 250U
#define PITCH_RECOVERY_PROGRESS_MIN_DEG 0.15f

#define PITCH_RECOVERY_NO_PROGRESS_MS 1500U
#define PITCH_RECOVERY_FEEDBACK_GRACE_MS 50U
#define PITCH_RECOVERY_FEEDBACK_MAX_AGE_MS 30U
#define PITCH_RECOVERY_DUPLICATE_LIMIT 20U
#define PITCH_RECOVERY_SAMPLE_GAP_MS 100U
#define PITCH_RECOVERY_TIMEOUT_MS 20000U

/* 越界保护：行程内、且远离两侧已测止挡。 */
#define PITCH_RECOVERY_MIN_PITCH_DEG (-5.0f)
#define PITCH_RECOVERY_MAX_PITCH_DEG 32.0f
#define PITCH_RECOVERY_MIN_ENCODER_DEG 40.0f
#define PITCH_RECOVERY_MAX_ENCODER_DEG 115.0f

typedef enum {
    PITCH_RECOVERY_IDLE = 0, /* 上电默认停机，等待触发 */
    PITCH_RECOVERY_RUNNING,  /* 受限抬头运动中 */
    PITCH_RECOVERY_HOLD,     /* 已到零位附近，保持位姿 */
    PITCH_RECOVERY_HANDOFF,  /* 到位后释放 SB：交给角度环保持，SA 仍上位 */
    PITCH_RECOVERY_FAULT,    /* 中止并锁存，需释放触发后重新触发 */
} PitchRecoveryState;

typedef enum {
    PITCH_RECOVERY_FAULT_NONE = 0,
    PITCH_RECOVERY_FAULT_FEEDBACK,
    PITCH_RECOVERY_FAULT_DIRECTION,
    PITCH_RECOVERY_FAULT_NO_PROGRESS,
    PITCH_RECOVERY_FAULT_TIMEOUT,
    PITCH_RECOVERY_FAULT_LIMIT,
    PITCH_RECOVERY_FAULT_SPEED,
    PITCH_RECOVERY_FAULT_SA_DOWN,
} PitchRecoveryFault;

typedef enum {
    PITCH_RECOVERY_OUTPUT_NONE = 0,
    PITCH_RECOVERY_OUTPUT_SPEED, /* 独立限幅的速度模式 */
    PITCH_RECOVERY_OUTPUT_HOLD,  /* 现有角度环保持 hold_deg */
} PitchRecoveryOutputMode;

typedef struct {
    uint32_t now_ms;      /* 控制循环当前时间，仅用于计算反馈年龄 */
    bool trigger;         /* 本地操作员触发，上升沿有效 */
    bool remote_ok;       /* 遥控链路有效；失效时中止/停机 */
    bool sa_down;         /* SA 下位：RUNNING 中止；HOLD 中用于交接 */
    bool imu_valid;
    float pitch_deg;
    float rate_dps;
    uint32_t imu_ms;      /* 最新 IMU 样本时间 */
    uint32_t imu_seq;     /* 最新 IMU 样本序号 */
    bool motor_valid;
    float encoder_deg;
    uint32_t motor_ms;    /* 最新电机反馈样本时间 */
    uint32_t motor_seq;   /* 最新电机反馈序号 */
} PitchRecoveryInput;

typedef struct {
    PitchRecoveryOutputMode mode;
    float speed_dps;
    float hold_deg;
    float output_limit;
} PitchRecoveryOutput;

typedef struct {
    PitchRecoveryState state;
    PitchRecoveryFault fault;
    bool trigger_prev;
    bool trigger_released; /* 上电后至少观察到一次释放 */
    bool sa_safe_seen;     /* 上电后至少观察到一次 SA 安全位（下位） */
    bool braking;          /* 已进入 ±2°，正在减速停留 */
    bool have_sample;
    uint32_t last_call_ms;
    uint32_t last_motor_ms;
    uint32_t last_motor_seq;
    uint32_t last_imu_seq;
    uint32_t run_start_ms;
    uint32_t feedback_bad_ms;
    uint32_t duplicate_count;
    uint32_t still_ms;
    uint32_t hold_ok_ms;
    uint32_t progress_ms;
    float still_pitch;
    float still_encoder;
    float progress_pitch;
    float progress_encoder;
    float hold_deg;
} PitchRecovery;

typedef struct {
    bool seen;
    uint32_t seq;
    uint32_t ms;
} PitchSampleTracker;

/** 只有源序号变化（真实新样本）才更新时间；重复/无效采集保持旧时间。 */
void PitchSampleTrack(PitchSampleTracker *tracker, uint32_t source_seq,
                      uint32_t now_ms);

void PitchRecoveryInit(PitchRecovery *recovery);
void PitchRecoveryStep(PitchRecovery *recovery,
                       const PitchRecoveryInput *input,
                       PitchRecoveryOutput *output);
/** HOLD 交接给普通角度环时主动释放，避免重复占用输出。 */
void PitchRecoveryRelease(PitchRecovery *recovery);
/** 恢复状态机是否占有电机输出（RUNNING/HOLD）。 */
bool PitchRecoveryOwnsMotor(const PitchRecovery *recovery);
/** 是否应隔离普通台架/增益写入（非 IDLE，含 FAULT）。 */
bool PitchRecoveryBlocksControl(const PitchRecovery *recovery);

#endif