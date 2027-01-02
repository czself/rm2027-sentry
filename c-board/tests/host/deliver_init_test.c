#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "deliver.h"
#include "robot_config.h"

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

static DJIMotorInstance motors[3];
static Motor_Init_Config_s motor_configs[3];
static unsigned motor_count;
static bool loader_init_fails;

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    assert(motor_count < 3U);
    const unsigned index = motor_count++;
    motor_configs[index] = *config;
    if (loader_init_fails && config->motor_type == M2006) {
        return NULL;
    }

    DJIMotorInstance *motor = &motors[index];
    motor->motor_type = config->motor_type;
    motor->motor_settings = config->controller_setting_init_config;
    motor->command_mailbox.settings = config->controller_setting_init_config;
    motor->command_mailbox.working_state = MOTOR_ENALBED;
    /* Match the driver's unlocked startup defaults. */
    motor->angle_feedback_sign = 1;
    motor->angle_feedback_locked = 0U;
    return motor;
}

bool DJIMotorGetCommand(const DJIMotorInstance *motor, DJIMotorCommand *command)
{
    *command = motor->command_mailbox;
    return true;
}

bool DJIMotorPublishCommand(DJIMotorInstance *motor, const DJIMotorCommand *command)
{
    motor->command_mailbox = *command;
    return true;
}

int main(void)
{
    assert(Deliver_Init());
    assert(motor_count == 3U);
    const DJIMotorInstance *loader = &motors[2];
    assert(loader->motor_type == M2006);
    assert(motor_configs[2].can_init_config.can_handle == &LOADER_CAN);
    assert(motor_configs[2].can_init_config.tx_id == LOADER_MOTOR_ID);
    assert(loader->motor_settings.angle_feedback_source == MOTOR_FEED);
    assert(loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_NORMAL);
    assert(loader->angle_feedback_sign == 1);
    assert(loader->angle_feedback_locked == 1U);
    assert(loader->command_mailbox.working_state == MOTOR_STOP);
    assert(loader->command_mailbox.reference == 0.0f);
    for (unsigned i = 0U; i < 2U; ++i) {
        assert(motors[i].angle_feedback_locked == 0U);
    }

    /* Failed loader registration must still return false without dereferencing it. */
    memset(motors, 0, sizeof(motors));
    motor_count = 0U;
    loader_init_fails = true;
    assert(!Deliver_Init());
    assert(motor_count == 3U);

    puts("rm_robot loader angle feedback initialization tests passed");
    return 0;
}
