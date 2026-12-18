#include "diag_uart.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"

#include <stdio.h>

uint32_t uart_ack_errors;
static USARTInstance *uart;
static uint32_t rx_lines;

static void SystemClock_Config(void);

/* Deferred dispatch runs in the UART service loop, when the heartbeat DMA has released TX.
 * USB and DMA can split one line or deliver multiple lines together. */
static void ReceiveText(void)
{
    static char line[97];
    static size_t used;
    static bool discard;

    for (uint16_t i = 0; i < uart->recv_len; ++i) {
        uint8_t ch = uart->recv_buff[i];
        if (ch != '\r' && ch != '\n') {
            if (ch < 32U || ch > 126U || used >= sizeof(line) - 1U) {
                discard = true;
            } else if (!discard) {
                line[used++] = (char)ch;
            }
            continue;
        }
        if (used && !discard) {
            line[used] = '\0';
            char reply[160];
            int length = snprintf(reply, sizeof(reply),
                "[UART2_ACK] rx=%lu errors=%lu data=%s\r\n",
                (unsigned long)++rx_lines, (unsigned long)uart->error_count, line);
            if (length <= 0 || (size_t)length >= sizeof(reply) ||
                !USARTSend(uart, (uint8_t *)reply, (uint16_t)length,
                           USART_TRANSFER_BLOCKING)) {
                uart_ack_errors++;
            }
        }
        used = 0;
        discard = false;
    }
}

USARTInstance *DiagUart_Init(void)
{
    /* The board's TIM14 tick IRQ also examines htim8. Give that inactive
     * handle a valid register base before HAL_Init enables the tick IRQ. */
    htim8.Instance = TIM8;
    HAL_Init();
    SystemClock_Config();
    /* DMA clocks must be enabled before MX_USART1_UART_Init configures DMA. */
    MX_DMA_Init();
    MX_USART1_UART_Init();
    const USART_Init_Config_s config = {
        .usart_handle = &huart1,
        .recv_buff_size = USART_RX_BUFFER_CAPACITY,
        .module_callback = ReceiveText,
    };
    if (!USARTConfigureDispatch(USART_DISPATCH_DEFERRED)) {
        Error_Handler();
    }
    uart = USARTRegister(&config);
    if (!uart) {
        Error_Handler();
    }
    return uart;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM14) {
        HAL_IncTick();
    }
}

/* Same 12 MHz HSE / 168 MHz SYSCLK configuration as the board demos. */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clocks = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 6;
    osc.PLL.PLLN = 168;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }
    clocks.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clocks.APB1CLKDivider = RCC_HCLK_DIV4;
    clocks.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}
