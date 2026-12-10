#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_usart.h"
#include "camera_pitch.h"
#include "can.h"
#include "daemon.h"
#include "dji_motor.h"
#include "dma.h"
#include "et08_control_layout.h"
#include "et08_remote.h"
#include "gpio.h"
#include "ins_task.h"
#include "pitch_output_policy.h"
#include "pitch_recovery.h"
#include "rm_watchdog.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

enum {
    BENCH_OFF = 0,
    BENCH_ACTIVE,
    BENCH_HOLD,
};

#define BENCH_TIMEOUT_MS 350U
#define BENCH_TARGET_LIMIT_DEG 5.0f
#define BENCH_ANGLE_GUARD_DEG 6.5f
#define BENCH_RATE_GUARD_DEG_S 15.0f
#define BENCH_REFERENCE_STEP_DEG 0.06f

static CameraPitchRx camera_rx;
static CameraPitchReference reference;
static USARTInstance *camera_uart;
static USARTInstance *tuning_uart;
static DJIMotorInstance *pitch_motor;
static float visual_gain = 0.45f;
static float imu_pitch_deg;
static float imu_rate_deg_s;
static bool saw_safe_switch;
static bool armed;
static uint32_t armed_ms;
static uint16_t applied_seq;
static uint32_t applied_ms;
static bool applied_sample;
static unsigned bench_state;
static uint32_t bench_command_ms;
static bool recovery_driving;
/* 真实反馈样本：只在驱动确认的新样本上更新（见 PitchSampleTrack）。 */
static PitchSampleTracker imu_sample;
static PitchSampleTracker motor_sample;

/* 恢复状态机与它在正常控制链之外临时借用的电机设置。 */
#if PITCH_RECOVERY_ENABLE
static PitchRecovery recovery;
static PitchRecoveryOutputMode recovery_applied_mode;
static float normal_speed_max_out;
#endif
/* 正常控制链的原始设置；恢复期间只临时改写速度环 MaxOut。 */
static Motor_Control_Setting_s normal_motor_settings;

#if PITCH_RECOVERY_ENABLE
/* 恢复模式只借用速度环并临时收紧 MaxOut；退出时恢复原值并清 PID。 */
static void RecoveryApplyOutputMode(PitchRecoveryOutputMode mode)
{
    if (mode == recovery_applied_mode) {
        return;
    }
    if (mode == PITCH_RECOVERY_OUTPUT_SPEED) {
        pitch_motor->motor_controller.speed_PID.MaxOut =
            PITCH_RECOVERY_OUTPUT_LIMIT;
        PIDReset(&pitch_motor->motor_controller.speed_PID);
        PIDReset(&pitch_motor->motor_controller.angle_PID);
    } else if (recovery_applied_mode == PITCH_RECOVERY_OUTPUT_SPEED) {
        pitch_motor->motor_controller.speed_PID.MaxOut = normal_speed_max_out;
        PIDReset(&pitch_motor->motor_controller.speed_PID);
        PIDReset(&pitch_motor->motor_controller.angle_PID);
    }
    /* HOLD 与普通角度环使用同一套环，交接时保留 PID 积分以保持连续。 */
    recovery_applied_mode = mode;
}
#endif

static void CameraRxCallback(void)
{
    const uint32_t now_ms = HAL_GetTick();
    for (uint16_t i = 0; i < camera_uart->recv_len; ++i) {
        CameraPitchReceive(&camera_rx, camera_uart->recv_buff[i], now_ms);
    }
}

static void ApplyTuning(const char *line)
{
    CameraPitchTuning tuning;
    /* 恢复期间（含 FAULT）隔离增益写入。 */
#if PITCH_RECOVERY_ENABLE
    if (PitchRecoveryBlocksControl(&recovery)) {
        return;
    }
#endif
    /* 台架模式：bench 占有云台（ACTIVE/HOLD）时允许在线改增益，
     * 让上位机可以自动"改参->阶跃->评分"；非 bench 且 armed 时仍禁止，
     * 防止正常视觉/飞行模式下误改。 */
    if ((armed && bench_state == BENCH_OFF) ||
        !CameraPitchParseTuning(line, &tuning)) {
        return;
    }
    if (tuning.loop == CAMERA_TUNE_VISUAL) {
        visual_gain = tuning.gains[0];
        return;
    }
    PIDInstance *pid = tuning.loop == CAMERA_TUNE_ANGLE
        ? &pitch_motor->motor_controller.angle_PID : &pitch_motor->motor_controller.speed_PID;
    pid->Kp = tuning.gains[0];
    pid->Ki = tuning.gains[1];
    pid->Kd = tuning.gains[2];
    PIDReset(pid);
}

static void HoldBenchPosition(void)
{
    bench_state = BENCH_HOLD;
    reference.following = false;
    reference.goal_deg = fminf(reference.max_deg, fmaxf(reference.min_deg, imu_pitch_deg));
    reference.reference_deg = reference.goal_deg;
}

static void ApplyBenchCommand(const char *line)
{
    if (!armed || bench_state == BENCH_HOLD) {
        return;
    }
#if PITCH_RECOVERY_ENABLE
    /* 恢复期间隔离普通台架指令。 */
    if (PitchRecoveryBlocksControl(&recovery)) {
        return;
    }
#endif
    if (strcmp(line, "HOLD") == 0) {
        if (bench_state == BENCH_ACTIVE) {
            HoldBenchPosition();
        }
        return;
    }
    char *end;
    const long millideg = strtol(line, &end, 10);
    const float angle = (float)millideg * 0.001f;
    if (end == line || *end != '\0' || fabsf(angle) > BENCH_TARGET_LIMIT_DEG ||
        angle < reference.min_deg + 1.0f || angle > reference.max_deg - 1.0f) {
        return;
    }
    if (bench_state == BENCH_OFF && (reference.following || fabsf(imu_pitch_deg) > 2.0f ||
                                    fabsf(angle - imu_pitch_deg) > 0.3f)) {
        return;
    }
    bench_state = BENCH_ACTIVE;
    bench_command_ms = HAL_GetTick();
    reference.goal_deg = angle;
    reference.following = false;
}

static void TuningRxCallback(void)
{
    static char line[40];
    static unsigned length;
    static bool invalid;
    for (uint16_t i = 0; i < tuning_uart->recv_len; ++i) {
        const uint8_t byte = tuning_uart->recv_buff[i];
        if (byte == '\r' || byte == '\n') {
            if (length != 0U && !invalid) {
                line[length] = '\0';
                if (strncmp(line, "PB ", 3U) == 0) {
                    ApplyBenchCommand(line + 3);
                } else {
                    ApplyTuning(line);
                }
            }
            length = 0U;
            invalid = false;
        } else if (length >= sizeof(line) - 1U || (byte < 32U && byte != '\t') || byte > 126U) {
            invalid = true;
        } else if (!invalid) {
            line[length++] = (char)byte;
        }
    }
}

static DJIMotorInstance *InitPitch(void)
{
    Motor_Init_Config_s config = {
        .motor_type = GM6020,
        .can_init_config = {.can_handle = &hcan2, .tx_id = 1U},
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 15.0f, .Kd = 0.15f, .MaxOut = 35.0f,
                .Improve = PID_Derivative_On_Measurement,
            },
            .speed_PID = {
                .Kp = 10.0f, .Ki = 12.0f, .IntegralLimit = 5500.0f, .MaxOut = 8000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
            },
            .other_angle_feedback_ptr = &imu_pitch_deg,
            .other_speed_feedback_ptr = &imu_rate_deg_s,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, .speed_feedback_source = OTHER_FEED,
            .speed_unit = MOTOR_SPEED_DEG_PER_SEC,
            .outer_loop_type = ANGLE_LOOP, .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    };
    return DJIMotorInit(&config);
}

static void MotorStep(uint32_t now_ms)
{
    ET08_Ctrl_t input;
    attitude_t attitude;
    const bool attitude_ok = INS_Read(&attitude) && isfinite(attitude.Pitch) &&
                             isfinite(attitude.Gyro[0]);
    const bool remote_ok = ET08_Read(&input) && input.failsafe == 0U &&
                           input.frame_lost == 0U;
    const RemoteControlSwitchPosition sa = remote_ok
        ? ET08_ControlDecodeUpperSwitch(input.switch_sa_sb_state) : REMOTE_SWITCH_INVALID;
    const bool bench_in_bounds = bench_state == BENCH_OFF ||
        (attitude_ok && fabsf(attitude.Pitch) < BENCH_ANGLE_GUARD_DEG &&
         fabsf(attitude.Gyro[0] * 57.2957795f) < BENCH_RATE_GUARD_DEG_S);
    const bool healthy = attitude_ok && bench_in_bounds && DJIMotorIsOnline(pitch_motor) &&
                         attitude.Pitch >= CAMERA_PITCH_MIN_DEG - 1.0f &&
                         attitude.Pitch <= CAMERA_PITCH_MAX_DEG + 1.0f;

    if (attitude_ok) {
        imu_pitch_deg = attitude.Pitch;
        imu_rate_deg_s = attitude.Gyro[0] * 57.2957795f;
    }
    if (!healthy || sa == REMOTE_SWITCH_INVALID) {
        saw_safe_switch = false;
        armed = false;
    } else if (sa == REMOTE_SWITCH_DOWN) {
        saw_safe_switch = true;
        armed = false;
    } else if (!armed && saw_safe_switch) {
        saw_safe_switch = false;
        if (fabsf(imu_pitch_deg) <= 5.0f) {
            CameraPitchResetReference(&reference, imu_pitch_deg);
            armed_ms = now_ms;
            applied_sample = false;
            armed = true;
        }
    }
    if (!armed) {
        bench_state = BENCH_OFF;
    }

    PitchRecoveryOutput recovery_output = {
        .mode = PITCH_RECOVERY_OUTPUT_NONE,
        .speed_dps = 0.0f,
        .hold_deg = 0.0f,
        .output_limit = PITCH_RECOVERY_OUTPUT_LIMIT,
    };
#if PITCH_RECOVERY_ENABLE
    const RemoteControlSwitchPosition sb = remote_ok
        ? ET08_ControlDecodeLowerSwitch(input.switch_sa_sb_state)
        : REMOTE_SWITCH_INVALID;
    DJI_Motor_Measure_s measure = {0};
    const bool measure_ok = DJIMotorGetMeasure(pitch_motor, &measure);
    const uint32_t feed = pitch_motor->feed_cnt;
    PitchSampleTrack(&motor_sample, feed, now_ms);
    const PitchRecoveryInput recovery_input = {
        .now_ms = now_ms,
        .trigger = remote_ok && sb == REMOTE_SWITCH_DOWN,
        .remote_ok = remote_ok,
        .sa_down = sa == REMOTE_SWITCH_DOWN,
        .imu_valid = attitude_ok,
        .pitch_deg = attitude_ok ? attitude.Pitch : 0.0f,
        .rate_dps = attitude_ok ? attitude.Gyro[0] * 57.2957795f : 0.0f,
        .imu_ms = imu_sample.ms,
        .imu_seq = imu_sample.seq,
        .motor_valid = measure_ok,
        .encoder_deg = measure_ok ? measure.total_angle : 0.0f,
        .motor_ms = motor_sample.ms,
        .motor_seq = motor_sample.seq,
    };
    PitchRecoveryStep(&recovery, &recovery_input, &recovery_output);
    RecoveryApplyOutputMode(recovery_output.mode);
    recovery_driving = recovery_output.mode != PITCH_RECOVERY_OUTPUT_NONE;
#endif

    PitchOutputInput policy_input = {
        .armed = armed,
        .sa_up = sa == REMOTE_SWITCH_UP,
        .remote_ok = remote_ok,
        .attitude_ok = attitude_ok,
        .motor_online = DJIMotorIsOnline(pitch_motor),
#if PITCH_RECOVERY_ENABLE
        .recovery_state = recovery.state,
        .recovery_output = recovery_output.mode,
        .recovery_speed_dps = recovery_output.speed_dps,
        .hold_deg = recovery_output.hold_deg,
#else
        .recovery_state = PITCH_RECOVERY_IDLE,
        .recovery_output = PITCH_RECOVERY_OUTPUT_NONE,
        .recovery_speed_dps = 0.0f,
        .hold_deg = 0.0f,
#endif
    };
    PitchOutputDecision decision;
    PitchOutputDecide(&policy_input, &decision);

    if (decision.release_recovery) {
        /* 到位后释放 SB 的安全交接：SA 保持上位，直接由普通角度环接管。 */
        CameraPitchResetReference(&reference, decision.reference);
        armed_ms = now_ms;
        applied_sample = false;
#if PITCH_RECOVERY_ENABLE
        PitchRecoveryRelease(&recovery);
        recovery_output.mode = PITCH_RECOVERY_OUTPUT_NONE;
#endif
        recovery_driving = false;
    }
    armed = decision.armed;

    bool command_submitted = false;
    DJIMotorCommand command;
    if (!DJIMotorGetCommand(pitch_motor, &command)) {
        armed = false;
    } else {
        command.settings = normal_motor_settings;
        if (decision.mode == PITCH_OUTPUT_RECOVERY_SPEED) {
            /* 恢复只走速度环，并使用独立的 MaxOut 限制。 */
            command.settings.outer_loop_type = SPEED_LOOP;
            command.settings.close_loop_type = SPEED_LOOP;
            command.reference = decision.reference;
            command.working_state = MOTOR_ENALBED;
        } else if (decision.mode == PITCH_OUTPUT_RECOVERY_HOLD) {
            command.reference = decision.reference;
            command.working_state = MOTOR_ENALBED;
        } else if (decision.mode == PITCH_OUTPUT_NORMAL && decision.armed) {
            command.reference = reference.reference_deg;
            command.working_state = MOTOR_ENALBED;
        } else {
            command.reference = 0.0f;
            command.working_state = MOTOR_STOP;
        }
        command_submitted = DJIMotorPublishCommand(pitch_motor, &command);
        armed = command_submitted && armed;
    }
    /* 取读或发布失败时不得沿用未提交的决策打开输出门。 */
    DJIMotorSetGlobalOutputEnabled(
        PitchOutputEnable(decision.enabled, command_submitted));
    DJIMotorControl();
}

static void CameraStep(uint32_t now_ms)
{
    if (!armed) {
        reference.following = false;
        return;
    }
    if (bench_state == BENCH_ACTIVE) {
        if (now_ms - bench_command_ms >= BENCH_TIMEOUT_MS) {
            HoldBenchPosition();
        } else {
            const float delta = reference.goal_deg - reference.reference_deg;
            reference.reference_deg += fminf(BENCH_REFERENCE_STEP_DEG,
                                            fmaxf(-BENCH_REFERENCE_STEP_DEG, delta));
        }
    }
    if (bench_state != BENCH_OFF) {
        return;
    }
    const uint32_t age_ms = now_ms - camera_rx.received_ms;
    const bool fresh = camera_rx.valid && age_ms < CAMERA_PITCH_TIMEOUT_MS &&
                       age_ms < now_ms - armed_ms;
    const bool new_frame = fresh && (!applied_sample || camera_rx.seq != applied_seq ||
                                   camera_rx.received_ms != applied_ms);
    CameraPitchUpdateReference(&reference, imu_pitch_deg, fresh, new_frame,
                               camera_rx.error_deg, visual_gain);
    if (new_frame) {
        applied_seq = camera_rx.seq;
        applied_ms = camera_rx.received_ms;
        applied_sample = true;
    }
}

static void SendVofa(uint32_t now_ms)
{
    static struct {
        float channels[22];
        uint8_t tail[4];
    } frame = {.tail = {0x00, 0x00, 0x80, 0x7f}};
    DJIMotorControlSnapshot control = {0};
    DJI_Motor_Measure_s measure;

    if (huart6.gState != HAL_UART_STATE_READY) {
        return;
    }
    (void)DJIMotorGetControlSnapshot(pitch_motor, &control);
    const bool motor_feedback_valid = DJIMotorIsOnline(pitch_motor) &&
                                      DJIMotorGetMeasure(pitch_motor, &measure);
    frame.channels[0] = (float)now_ms;
    frame.channels[1] = (float)armed;
    frame.channels[2] = (float)(reference.following || recovery_driving);
    frame.channels[3] = (float)camera_rx.seq;
    frame.channels[4] = camera_rx.error_deg;
    frame.channels[5] = reference.goal_deg;
    frame.channels[6] = reference.reference_deg;
    frame.channels[7] = imu_pitch_deg;
    frame.channels[8] = control.speed.reference;
    frame.channels[9] = imu_rate_deg_s;
    frame.channels[10] = control.final_output;
    frame.channels[11] = visual_gain;
    frame.channels[12] = pitch_motor->motor_controller.angle_PID.Kp;
    frame.channels[13] = pitch_motor->motor_controller.angle_PID.Ki;
    frame.channels[14] = pitch_motor->motor_controller.angle_PID.Kd;
    frame.channels[15] = pitch_motor->motor_controller.speed_PID.Kp;
    frame.channels[16] = pitch_motor->motor_controller.speed_PID.Ki;
    frame.channels[17] = pitch_motor->motor_controller.speed_PID.Kd;
    frame.channels[18] = motor_feedback_valid ? (float)measure.real_current : 32768.0f;
    frame.channels[19] = motor_feedback_valid ? (float)measure.temperature : -1.0f;
    frame.channels[20] = motor_feedback_valid ? measure.total_angle : 0.0f;
    frame.channels[21] = (float)bench_state;
    (void)HAL_UART_Transmit_DMA(&huart6, (uint8_t *)&frame, sizeof(frame));
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef oscillator = {0};
    RCC_ClkInitTypeDef clock = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    oscillator.HSEState = RCC_HSE_ON;
    oscillator.PLL.PLLState = RCC_PLL_ON;
    oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    oscillator.PLL.PLLM = 6;
    oscillator.PLL.PLLN = 168;
    oscillator.PLL.PLLP = RCC_PLLP_DIV2;
    oscillator.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) {
        Error_Handler();
    }
    clock.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                      RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider = RCC_HCLK_DIV4;
    clock.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM14) {
        HAL_IncTick();
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    /* CANStartService starts both controllers even with only a CAN2 endpoint. */
    MX_CAN1_Init();
    MX_CAN2_Init();
    MX_SPI1_Init();
    MX_TIM10_Init();
    MX_USART1_UART_Init();
    MX_USART3_UART_Init();
    MX_USART6_UART_Init();

    DWT_Init(168U);
    DaemonServiceInit();
    DJIMotorSetGlobalOutputEnabled(false);
    if (!DJIMotorSetCommandTimeout(100U) || !CANConfigureDispatch(CAN_DISPATCH_DEFERRED) ||
        !USARTConfigureDispatch(USART_DISPATCH_DEFERRED) || INS_InitWithTimeout(15000U) == NULL) {
        Error_Handler();
    }
    const USART_Init_Config_s camera_config = {
        .recv_buff_size = 64U, .usart_handle = &huart1, .module_callback = CameraRxCallback,
    };
    const USART_Init_Config_s tuning_config = {
        .recv_buff_size = 64U, .usart_handle = &huart6, .module_callback = TuningRxCallback,
    };
    camera_uart = USARTRegister(&camera_config);
    pitch_motor = InitPitch();
    if (camera_uart == NULL || pitch_motor == NULL ||
        ET08_InitWithTimeout(&huart3, 100U) == NULL ||
        (tuning_uart = USARTRegister(&tuning_config)) == NULL || !RmWatchdog_Start(1000U)) {
        Error_Handler();
    }

    /* 记录正常控制链设置，供恢复模式临时切换速度环后恢复。 */
    DJIMotorCommand initial_command;
    (void)DJIMotorGetCommand(pitch_motor, &initial_command);
    normal_motor_settings = initial_command.settings;
#if PITCH_RECOVERY_ENABLE
    normal_speed_max_out = pitch_motor->motor_controller.speed_PID.MaxOut;
    recovery_applied_mode = PITCH_RECOVERY_OUTPUT_NONE;
    PitchRecoveryInit(&recovery);
#endif

    uint32_t last_imu = HAL_GetTick();
    uint32_t last_motor = last_imu;
    uint32_t last_camera = last_imu;
    for (;;) {
        const uint32_t now_ms = HAL_GetTick();
        if (now_ms != last_imu) {
            last_imu = now_ms;
            INS_Task();
            /* 只有 BMI088 真正读到新陀螺仪样本才推进 IMU 新鲜度。 */
            PitchSampleTrack(&imu_sample, BMI088_GyroSampleSeq, now_ms);
        }
        if (now_ms - last_motor >= 5U) {
            last_motor = now_ms;
            (void)CANDispatchPending(0U);
            (void)USARTDispatchPending(0U);
            DaemonTask();
            MotorStep(now_ms);
            (void)RmWatchdog_Refresh();
        }
        if (now_ms - last_camera >= CAMERA_PITCH_PERIOD_MS) {
            last_camera = now_ms;
            CameraStep(now_ms);
            SendVofa(now_ms);
        }
    }
}
