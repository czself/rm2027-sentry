/* RoboMaster C: FS-iA10B SERVO -> DBUS. Only USART3 RX and USART6 TX are active. */
#include "stm32f4xx_hal.h"
#include <stdio.h>

enum { FRAME_SIZE = 25, CHANNELS = 10 };

/* Also visible over SWD without connecting the debug serial cable. */
typedef struct {
    uint32_t bytes, frames, errors, bad, lost, last_ms, flags;
    uint16_t ch[CHANNELS];
} SbusState;

volatile SbusState sbus;

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static void configure_clock(void)
{
    /* The board's 12 MHz crystal gives an exact divisor of 120 for S.BUS. */
    RCC_OscInitTypeDef osc = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSE,
        .HSEState = RCC_HSE_ON,
        .PLL.PLLState = RCC_PLL_NONE
    };
    RCC_ClkInitTypeDef clk = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
        .SYSCLKSource = RCC_SYSCLKSOURCE_HSE,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
        .APB1CLKDivider = RCC_HCLK_DIV1,
        .APB2CLKDivider = RCC_HCLK_DIV1
    };
    if (HAL_RCC_OscConfig(&osc) == HAL_OK) {
        HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0);
    }
}

static void configure_ports(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    GPIO_InitTypeDef pin = {
        .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_HIGH,
        .Pin = GPIO_PIN_11, .Alternate = GPIO_AF7_USART3
    };
    HAL_GPIO_Init(GPIOC, &pin);
    pin.Pin = GPIO_PIN_14;
    pin.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &pin);

    /* DBUS has the inverter on the board. M includes parity on STM32F4. */
    USART3->BRR = (HAL_RCC_GetPCLK1Freq() + 50000U) / 100000U;
    USART3->CR2 = USART_CR2_STOP_1;
    USART3->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_RXNEIE |
                  USART_CR1_M | USART_CR1_PCE;
    NVIC_SetPriority(USART3_IRQn, 2);
    NVIC_EnableIRQ(USART3_IRQn);

    /* Case marking UART1 = USART6. The debug port accepts no commands. */
    USART6->BRR = (HAL_RCC_GetPCLK2Freq() + 57600U) / 115200U;
    USART6->CR1 = USART_CR1_UE | USART_CR1_TE;
}

void USART3_IRQHandler(void)
{
    static uint8_t packet[FRAME_SIZE], used;
    static uint32_t last_byte;
    uint32_t status = USART3->SR;
    uint8_t b = (uint8_t)USART3->DR;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        sbus.errors++;
        used = 0;
        return;
    }
    if (!(status & USART_SR_RXNE)) return;
    sbus.bytes++;
    uint32_t now = HAL_GetTick();
    if (now - last_byte > 2U) used = 0;
    last_byte = now;
    if (!used && b != 0x0f) return;
    packet[used++] = b;
    if (used < FRAME_SIZE) return;
    used = 0;
    if (packet[24] != 0 && (packet[24] & 0xcfU) != 0x04U) {
        sbus.bad++;
        return;
    }
    /* The 11-bit values are packed contiguously from byte 1, LSB first. */
    for (unsigned i = 0; i < CHANNELS; i++) {
        const uint8_t *p = packet + 1 + (11U * i) / 8;
        uint32_t bits = p[0] | (p[1] << 8) | (p[2] << 16);
        sbus.ch[i] = (bits >> ((11U * i) % 8)) & 0x7ff;
    }
    sbus.flags = packet[23];
    if (sbus.flags & 4U) sbus.lost++;
    sbus.last_ms = now;
    sbus.frames++;
}

static void report(void)
{
    char line[210];
    __disable_irq();
    SbusState s = sbus;
    uint32_t now = HAL_GetTick();
    __enable_irq();
    const char *state = !s.frames ? "WAIT" : now - s.last_ms > 100 ? "STALE" :
                        s.flags & 8 ? "FAILSAFE" : s.flags & 4 ? "LOST" : "OK";
    int n = snprintf(line, sizeof line,
        "SBUS %s n=%lu rx=%lu err=%lu bad=%lu lost=%lu flags=%02lX "
        "CH1-10=%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
        state, (unsigned long)s.frames, (unsigned long)s.bytes,
        (unsigned long)s.errors, (unsigned long)s.bad, (unsigned long)s.lost,
        (unsigned long)s.flags, s.ch[0], s.ch[1], s.ch[2], s.ch[3], s.ch[4],
        s.ch[5], s.ch[6], s.ch[7], s.ch[8], s.ch[9]);
    for (int i = 0; i < n && i < (int)sizeof(line)-1; ++i) {
        while (!(USART6->SR & USART_SR_TXE)) {}
        USART6->DR = line[i];
    }
}

int main(void)
{
    HAL_Init();
    configure_clock();
    configure_ports();
    uint32_t last = HAL_GetTick();
    for (;;) {
        uint32_t now = HAL_GetTick();
        if (now - last >= 100U) {
            last = now;
            report();
        }
        __WFI();
    }
}
