/* Standalone UART + BMI088 diagnostic. No robot application tasks. */
#include "diag_uart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"
#include "ins_task.h"

#include <math.h>
#include <stdio.h>

static StaticTask_t imu_tcb, serial_tcb;
static StackType_t imu_stack[1024], serial_stack[1024];
static USARTInstance *uart;

static void ImuTask(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        INS_Task();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}

static void SendStatus(void)
{
    static char buffer[192];
    static unsigned long seq, drops;
    attitude_t a = {0};
    bool valid = INS_Read(&a) && isfinite(a.Yaw) && isfinite(a.Pitch) &&
                 isfinite(a.Roll) && fabsf(a.Yaw) <= 360.0f &&
                 fabsf(a.Pitch) <= 360.0f && fabsf(a.Roll) <= 360.0f;
    /* Only the serial task writes this buffer, after the last DMA completes. */
    if (!USARTIsReady(uart)) {
        ++drops;
        return;
    }
    int length = snprintf(buffer, sizeof(buffer),
        "[UART2_RTOS] seq=%lu ms=%lu imu=%u valid=%u ypr_mdeg=%ld,%ld,%ld "
        "err=%lu lost=%lu drops=%lu\r\n",
        seq++, (unsigned long)HAL_GetTick(), (unsigned)INS_GetInitStatus(),
        (unsigned)valid, valid ? (long)(a.Yaw * 1000) : 0L,
        valid ? (long)(a.Pitch * 1000) : 0L, valid ? (long)(a.Roll * 1000) : 0L,
        (unsigned long)(uart->error_count + uart->recovery_failure_count),
        (unsigned long)(uart->overwritten_event_count + uart->rejected_event_count),
        drops + uart_ack_errors);
    if (length <= 0 || (size_t)length >= sizeof(buffer) ||
        !USARTSend(uart, (uint8_t *)buffer, (uint16_t)length, USART_TRANSFER_DMA)) {
        ++drops;
    }
}

static void SerialTask(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    unsigned cycle = 0;
    for (;;) {
        if (USARTIsReady(uart)) {
            USARTDispatchPending(0U);
        }
        if (cycle++ % 4U == 0U) {
            SendStatus();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

int main(void)
{
    uart = DiagUart_Init();
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_TIM10_Init();
    DWT_Init(168U);
    /* Keep the UART usable even if sensor initialization fails. */
    if (INS_Init() != NULL &&
        !xTaskCreateStatic(ImuTask, "imu", 1024, NULL, 4, imu_stack, &imu_tcb)) {
        Error_Handler();
    }
    if (!xTaskCreateStatic(SerialTask, "uart", 1024, NULL, 3,
                           serial_stack, &serial_tcb)) {
        Error_Handler();
    }
    vTaskStartScheduler();
    Error_Handler();
}
