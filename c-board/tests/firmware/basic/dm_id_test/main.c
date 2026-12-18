/**
 * @file main.c
 * @brief 达妙 DM 电机“低速转圈 + 在线改 CAN ID”bring-up 测试
 *
 * 目的：用一块板子、一条 CAN 总线，端到端验证两件事：
 *   1) 指定 ID 的电机能按 MIT 模式低速连续旋转（kp=0，只用 kd 跟踪 v_des）；
 *   2) 不接上位机，直接用 0x7FF 寄存器通道把电机 ID 改掉，并且改完后
 *      用新 ID 还能继续控制、还能收到反馈。
 *
 * 硬件：
 *   - CAN1（PA11/PA12）接达妙 USB2CAN 或板上 CAN 收发器，总线 1 Mbps；
 *   - 电机单独供 24V；
 *   - 总线上只接这一台电机，避免同 ID 设备同时应答。
 *
 * 流程（默认 5s 后自动改 ID）：
 *   STAGE_SPIN_OLD  用 ID=0x01 连续低速转
 *   STAGE_CHANGE_ID 失能 -> 写 MST_ID/ESC_ID -> 存储参数
 *   STAGE_SPIN_NEW  用 ID=0x02 重新初始化并继续转
 *
 * GDB 在线调参（变量都是 volatile，运行中可直接 set）：
 *   (gdb) set variable g_dm_speed_rad_s = 2.5      # 调转速
 *   (gdb) set variable g_dm_kd = 0.3               # 调 MIT 阻尼
 *   (gdb) set variable g_dm_manual_change = 1      # 立刻改 ID，不等 5s
 *   (gdb) set variable g_dm_auto_change = 0        # 关掉自动改 ID，只转圈
 *
 * 判据：
 *   STAGE_SPIN_NEW 后日志里 id 变成 2、vel 接近 v_des、位置持续增大，
 *   即说明 ID 修改和反馈通道都切换成功；3s 内收不到新 ID 反馈会打印 WARNING。
 *
 * 编译/烧录：
 *   cmake --build build --target test_dm_id
 *   cmake --build build --target flash-test_dm_id
 */
#include "main.h"

#include "can.h"
#include "dma.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"

#include "bsp_init.h"
#include "bsp_log.h"
#include "dmmotor.h"

/* ---------------- 被测电机配置 ----------------
 * 出厂 CAN ID 一般是 0x01。Master ID 保持 0：反馈帧走 0x000，
 * 由 D[0] 低 4 位区分电机（与 docs/motor/wheelleg_joint_tuning.md 一致），
 * 这样多台电机可以共用一个反馈 ID，改 ID 时也不用动反馈通道。
 */
#define DM_TEST_OLD_MOTOR_ID 0x01U
#define DM_TEST_NEW_MOTOR_ID 0x06U
#define DM_TEST_MASTER_ID 0x00U

/* MIT 映射范围，必须与上位机/固件里的一致（DM-J4310-2EC 默认值） */
#define DM_TEST_P_RANGE 12.5f
#define DM_TEST_V_RANGE 45.0f
#define DM_TEST_T_RANGE 54.0f

/* 低速连续旋转：v_des 用 rad/s，1.5 rad/s ≈ 14 rpm */
#define DM_TEST_SPEED_RAD_S 1.5f
/* 4310 带负载时 0.5 的阻尼只能到 ~0.4 rad/s，2.0 能稳定转到 ~1.1 rad/s */
#define DM_TEST_KD 2.0f

/* 先转多久再改 ID */
#define DM_TEST_SPIN_BEFORE_MS 5000U

/* 新 ID 反馈等待超时 */
#define DM_TEST_FEEDBACK_TIMEOUT_MS 3000U

#define DM_TEST_LOG_PERIOD_MS 500U

typedef enum
{
    STAGE_SPIN_OLD = 0,
    STAGE_CHANGE_ID,
    STAGE_SPIN_NEW,
    STAGE_FAULT,
} DMTestStage;

/* ---------------- 运行时变量（GDB 可直接改） ---------------- */
volatile uint8_t g_dm_test_stage = STAGE_SPIN_OLD;
volatile uint16_t g_dm_new_id = DM_TEST_NEW_MOTOR_ID;
volatile uint16_t g_dm_new_master = DM_TEST_MASTER_ID;
volatile float g_dm_speed_rad_s = DM_TEST_SPEED_RAD_S;
volatile float g_dm_kd = DM_TEST_KD;
volatile uint32_t g_dm_spin_before_ms = DM_TEST_SPIN_BEFORE_MS;
volatile uint8_t g_dm_auto_change = 1U;
volatile uint8_t g_dm_manual_change = 0U;

static DMMotor_Handle *motor_old = NULL;
static DMMotor_Handle *motor_new = NULL;
static uint32_t stage_tick = 0;
static uint32_t log_tick = 0;
static uint8_t old_id_feedback_seen = 0;
static uint8_t old_id_feedback_warned = 0;
static uint8_t new_id_feedback_seen = 0;
static uint8_t new_id_feedback_warned = 0;
static uint8_t fault_latched = 0;

void SystemClock_Config(void);

static DMMotor_Handle *DMTest_InitMotor(uint16_t motor_id, uint16_t master_id);
static void DMTest_StartRotate(DMMotor_Handle *motor);
static void DMTest_ChangeId(void);
static void DMTest_Log(void);

/**
 * @brief 电机初始化统一入口。
 *
 * @note 用共享反馈 ID：master_id=0 时反馈帧落在 0x000，D[0] 低 4 位是电机 ID。
 *       这样改 ID 后不需要重新分配反馈过滤器，回填 mot->feedback 也由共享总线完成。
 */
static DMMotor_Handle *DMTest_InitMotor(uint16_t motor_id, uint16_t master_id) {
    DMMotor_InitConfig config = {
            .can_handle = &hcan1,
            .motor_id = motor_id,
            .master_id = master_id,
            .auto_clear_error = true,
            .auto_enable_mit = false,
            .auto_zero_position = false,
            .use_shared_feedback_id = true,
            .position_range = DM_TEST_P_RANGE,
            .velocity_range = DM_TEST_V_RANGE,
            .torque_range = DM_TEST_T_RANGE,
    };

    DMMotor_Handle *motor = DMMotor_Init(&config);
    if (motor == NULL) {
        LOGERROR("[dm_id_test] DM init failed, motor_id=%u", (unsigned)motor_id);
        return NULL;
    }
    LOGINFO("[dm_id_test] DM init ok, motor_id=0x%02X master_id=0x%02X", (unsigned)motor_id,
            (unsigned)master_id);
    return motor;
}

static void DMTest_StartRotate(DMMotor_Handle *motor) {
    if (motor == NULL) {
        return;
    }
    DMMotor_ClearError(motor, DM_MODE_MIT);
    DMMotor_Enable(motor, DM_MODE_MIT);
}

/**
 * @brief 失能 -> 改 ID -> 存储 -> 用新 ID 重建句柄并重新使能。
 *
 * 注意：写 ESC_ID 后电机立即改用新 ID 寻址，所以旧句柄之后发的命令
 * 它都不会再响应；必须重新 DMMotor_Init() 才能继续控制。
 */
static void DMTest_ChangeId(void) {
    const uint16_t old_id = DM_TEST_OLD_MOTOR_ID;
    const uint16_t new_id = g_dm_new_id;
    const uint16_t new_master = g_dm_new_master;

    LOGINFO("[dm_id_test] change id: 0x%02X -> 0x%02X (master 0x%02X)", (unsigned)old_id,
            (unsigned)new_id, (unsigned)new_master);

    /* 共享反馈模式用 D[0] 低 4 位区分电机，ID 超过 0x0F 会和错误码/其他电机串台 */
    if (new_id > 0x0FU) {
        LOGERROR("[dm_id_test] new id 0x%02X out of range (shared feedback supports 0x01-0x0F)",
                 (unsigned)new_id);
        g_dm_test_stage = STAGE_FAULT;
        return;
    }

    if (motor_old == NULL) {
        g_dm_test_stage = STAGE_FAULT;
        return;
    }

    /* 存储参数只在失能状态生效 */
    DMMotor_Disable(motor_old, DM_MODE_MIT);
    HAL_Delay(20);

    if (!DMMotor_ChangeCanId(motor_old, new_id, new_master)) {
        LOGERROR("[dm_id_test] change id frames rejected (bad argument)");
        g_dm_test_stage = STAGE_FAULT;
        return;
    }

    /* 给 flash 存储留时间（单次最长 30ms） */
    HAL_Delay(80);

    motor_new = DMTest_InitMotor(new_id, new_master);
    if (motor_new == NULL) {
        LOGERROR("[dm_id_test] re-init on new id failed");
        g_dm_test_stage = STAGE_FAULT;
        return;
    }

    DMTest_StartRotate(motor_new);
    new_id_feedback_seen = 0;
    new_id_feedback_warned = 0;
    stage_tick = HAL_GetTick();
    g_dm_test_stage = STAGE_SPIN_NEW;

    LOGINFO("[dm_id_test] now driving new id 0x%02X", (unsigned)new_id);
}

static void DMTest_Log(void) {
    const uint8_t stage = g_dm_test_stage;
    const DMMotor_Handle *motor = (stage == STAGE_SPIN_NEW) ? motor_new : motor_old;
    const DMMotor_Feedback *fb = DMMotor_GetFeedback(motor);

    if (fb == NULL) {
        return;
    }

    LOGINFO("[dm_id_test] stage=%u id=%u err=0x%02X pos=%d mrad vel=%d mrad/s tmos=%d trot=%d",
            (unsigned)stage, (unsigned)fb->motor_id, (unsigned)fb->error_state,
            (int)(fb->position_rad * 1000.0f), (int)(fb->velocity_rad_s * 1000.0f),
            (int)fb->mos_temp, (int)fb->rotor_temp);

    const uint32_t now = HAL_GetTick();

    if (stage == STAGE_SPIN_OLD) {
        if ((old_id_feedback_seen == 0U) && (fb->motor_id == (uint8_t)DM_TEST_OLD_MOTOR_ID)) {
            old_id_feedback_seen = 1U;
            LOGINFO("[dm_id_test] feedback OK on old id 0x%02X",
                    (unsigned)DM_TEST_OLD_MOTOR_ID);
        }
        if ((old_id_feedback_seen == 0U) && (old_id_feedback_warned == 0U) &&
            ((now - stage_tick) > DM_TEST_FEEDBACK_TIMEOUT_MS)) {
            old_id_feedback_warned = 1U;
            LOGWARNING("[dm_id_test] WARNING: no feedback on id 0x%02X; check CAN wiring, "
                       "Master ID and 1Mbps bitrate",
                       (unsigned)DM_TEST_OLD_MOTOR_ID);
        }
        return;
    }

    if (stage != STAGE_SPIN_NEW) {
        return;
    }
    if ((new_id_feedback_seen == 0U) && (fb->motor_id == (uint8_t)g_dm_new_id)) {
        new_id_feedback_seen = 1U;
        LOGINFO("[dm_id_test] PASS: feedback now reports id=%u on new CAN id",
                (unsigned)fb->motor_id);
    }
    if ((new_id_feedback_seen == 0U) && (new_id_feedback_warned == 0U) &&
        ((now - stage_tick) > DM_TEST_FEEDBACK_TIMEOUT_MS)) {
        new_id_feedback_warned = 1U;
        LOGWARNING("[dm_id_test] WARNING: no feedback from new id within %ums; "
                   "check wiring / whether the motor accepted the stored id",
                   (unsigned)DM_TEST_FEEDBACK_TIMEOUT_MS);
    }
}

int main(void) {
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_CAN1_Init();
    MX_USART6_UART_Init();

    BSPInit();
    LOGINFO("[dm_id_test] core init finished");

    motor_old = DMTest_InitMotor(DM_TEST_OLD_MOTOR_ID, DM_TEST_MASTER_ID);
    if (motor_old == NULL) {
        LOGERROR("[dm_id_test] cannot start without a motor handle");
        g_dm_test_stage = STAGE_FAULT;
    } else {
        DMTest_StartRotate(motor_old);
        stage_tick = HAL_GetTick();
        log_tick = stage_tick;
        LOGINFO("[dm_id_test] spinning id 0x%02X at %d mrad/s, change after %ums",
                (unsigned)DM_TEST_OLD_MOTOR_ID, (int)(g_dm_speed_rad_s * 1000.0f),
                (unsigned)g_dm_spin_before_ms);
    }

    while (1) {
        const uint32_t now = HAL_GetTick();

        switch (g_dm_test_stage) {
            case STAGE_SPIN_OLD:
                /* MIT 速度跟踪：kp=0，只靠 kd*(v_des-v) 产生力矩，实现连续慢转 */
                DMMotor_SendMIT(motor_old, 0.0f, g_dm_speed_rad_s, 0.0f, g_dm_kd, 0.0f);
                if ((g_dm_manual_change != 0U) ||
                    ((g_dm_auto_change != 0U) && ((now - stage_tick) >= g_dm_spin_before_ms))) {
                    g_dm_manual_change = 0U;
                    g_dm_test_stage = STAGE_CHANGE_ID;
                }
                break;

            case STAGE_CHANGE_ID:
                DMTest_ChangeId();
                break;

            case STAGE_SPIN_NEW:
                DMMotor_SendMIT(motor_new, 0.0f, g_dm_speed_rad_s, 0.0f, g_dm_kd, 0.0f);
                break;

            case STAGE_FAULT:
            default:
                /* 只失能一次，避免在故障态里 500Hz 刷失能帧 */
                if (fault_latched == 0U) {
                    fault_latched = 1U;
                    if (motor_old != NULL) {
                        DMMotor_Disable(motor_old, DM_MODE_MIT);
                    }
                    if (motor_new != NULL) {
                        DMMotor_Disable(motor_new, DM_MODE_MIT);
                    }
                    LOGERROR("[dm_id_test] fault latched, motor disabled");
                }
                break;
        }

        if ((now - log_tick) >= DM_TEST_LOG_PERIOD_MS) {
            log_tick = now;
            DMTest_Log();
        }

        /* 500Hz：MIT 模式需要持续发送才能维持使能 */
        HAL_Delay(2);
    }
}

/**
 * @brief HAL 时基：TIM14 每 1ms 触发一次，驱动 HAL_GetTick()/HAL_Delay()。
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM14) {
        HAL_IncTick();
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 6;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
            RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void) {
    __disable_irq();
    while (1) {
    }
}