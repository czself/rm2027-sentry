/**
 * @file main.c
 * @brief 最简串口收发示例（tests/firmware/basic/uart_echo_demo）
 *
 * 功能：收到什么就原样回发什么（echo），上电先发一条欢迎信息。
 *
 * ---------------------------- 硬件说明 ----------------------------
 * 使用 STM32 的 USART6（工程里已配置为 115200 8N1）。
 * 开发板外壳丝印 UART1 对应 STM32 的 UART6，即 3-pin 接口 J29：
 *   1 -> GND
 *   2 -> TXD
 *   3 -> RXD
 *
 * 与 USB-TTL 模块接线（注意交叉）：
 *   开发板 GND  <-> USB-TTL GND
 *   开发板 TXD  <-> USB-TTL RXD
 *   开发板 RXD  <-> USB-TTL TXD
 *
 * ---------------------------- 测试现象 ----------------------------
 * 上位机串口助手设置为 115200 8N1，打开后能看到 "uart echo ready"，
 * 之后发送任意字符，都会立刻被原样回显。
 */
#include "main.h"

#include "dma.h"
#include "gpio.h"
#include "usart.h"

#include "bsp_init.h"
#include "bsp_usart.h"

#include <string.h>

#define UART_RX_MAX 64U

static USARTInstance *uart = NULL;

/* 中断回调里只做搬运，真正的发送放到主循环，避免在 ISR 中阻塞 */
static uint8_t rx_stage[UART_RX_MAX];
static volatile uint16_t rx_pending = 0U;

/**
 * @brief USART6 接收完成回调（运行在中断上下文）
 */
static void UartOnRx(void)
{
    uint16_t len = uart->recv_len;
    if (len > UART_RX_MAX) {
        len = UART_RX_MAX;
    }
    memcpy(rx_stage, uart->recv_buff, len);
    rx_pending = len;
}

void SystemClock_Config(void);

int main(void) {
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART6_UART_Init();

    BSPInit();

    /* 注册 USART6：注册成功后底层会自动启动接收 DMA */
    USART_Init_Config_s config = {
            .usart_handle = &huart6,
            .recv_buff_size = UART_RX_MAX,
            .module_callback = UartOnRx,
    };
    uart = USARTRegister(&config);
    if (uart == NULL) {
        Error_Handler();
    }

    uint8_t hello[] = "uart echo ready\r\n";
    USARTSend(uart, hello, (uint16_t)(sizeof(hello) - 1U), USART_TRANSFER_BLOCKING);

    while (1) {
        if (rx_pending > 0U) {
            uint16_t len = rx_pending;
            rx_pending = 0U;
            USARTSend(uart, rx_stage, len, USART_TRANSFER_BLOCKING);
        }

        HAL_Delay(5);
    }
}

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