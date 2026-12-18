/**
 * C-board connector marked USART2: MCU USART1, PA9 TX / PB7 RX.
 * Standalone 921600 8N1 diagnostic: periodic TX plus numbered RX replies.
 */
#include "main.h"
#include "diag_uart.h"
#include "usart.h"

#include <stdbool.h>
#include <stdio.h>

#define TX_PERIOD_MS 500U
#define TX_TIMEOUT_MS 100U
#define DMA_TIMEOUT_MS 100U

/* Inspect this symbol in GDB if there is no serial output. */
typedef struct {
    uint32_t sequence;
    uint32_t blocking_ok;
    uint32_t dma_started;
    uint32_t dma_completed;
    uint32_t busy;
    uint32_t errors;
    uint32_t dma_timeouts;
    uint32_t last_hal_status;
    uint32_t last_uart_error;
} Uart2TxStats;

volatile Uart2TxStats g_uart2_tx_stats;

/* DMA owns this storage until USART1's transmit state returns to READY. */
static char tx_buffer[192];
static bool dma_pending;
static uint32_t dma_start_ms;
static USARTInstance *uart;

static void PollDma(uint32_t now)
{
    if (!dma_pending) {
        return;
    }
    if (huart1.gState == HAL_UART_STATE_READY) {
        dma_pending = false;
        g_uart2_tx_stats.last_uart_error = HAL_UART_GetError(&huart1);
        if (g_uart2_tx_stats.last_uart_error == HAL_UART_ERROR_NONE) {
            g_uart2_tx_stats.dma_completed++;
        } else {
            g_uart2_tx_stats.errors++;
        }
    } else if ((uint32_t)(now - dma_start_ms) >= DMA_TIMEOUT_MS) {
        g_uart2_tx_stats.dma_timeouts++;
        g_uart2_tx_stats.last_uart_error = HAL_UART_GetError(&huart1);
        /* Stop DMA before allowing any write to tx_buffer. */
        if (HAL_UART_AbortTransmit(&huart1) != HAL_OK) {
            Error_Handler();
        }
        dma_pending = false;
    }
}

static void SendTestLine(uint32_t now)
{
    HAL_StatusTypeDef status;
    const uint32_t sequence = g_uart2_tx_stats.sequence;
    const bool use_dma = (sequence & 1U) != 0U;
    int length;

    /* Check before formatting: active DMA must never see a rewritten buffer. */
    if (dma_pending || huart1.gState != HAL_UART_STATE_READY) {
        g_uart2_tx_stats.busy++;
        return;
    }

    length = snprintf(tx_buffer, sizeof(tx_buffer),
        "[UART2_TX] mcu=USART1 baud=921600 mode=%s seq=%lu ms=%lu "
        "block_ok=%lu dma_done=%lu err=%lu timeout=%lu pattern=0123456789ABCDEF\r\n",
        use_dma ? "DMA" : "BLOCKING",
        (unsigned long)sequence, (unsigned long)now,
        (unsigned long)g_uart2_tx_stats.blocking_ok,
        (unsigned long)g_uart2_tx_stats.dma_completed,
        (unsigned long)(g_uart2_tx_stats.errors + uart_ack_errors),
        (unsigned long)g_uart2_tx_stats.dma_timeouts);
    if (length <= 0 || (size_t)length >= sizeof(tx_buffer)) {
        g_uart2_tx_stats.errors++;
        return;
    }

    g_uart2_tx_stats.sequence++;
    if (use_dma) {
        status = HAL_UART_Transmit_DMA(&huart1, (uint8_t *)tx_buffer,
                                       (uint16_t)length);
    } else {
        status = HAL_UART_Transmit(&huart1, (uint8_t *)tx_buffer,
                                   (uint16_t)length, TX_TIMEOUT_MS);
    }
    g_uart2_tx_stats.last_hal_status = (uint32_t)status;

    if (status == HAL_OK) {
        if (use_dma) {
            dma_pending = true;
            dma_start_ms = HAL_GetTick();
            g_uart2_tx_stats.dma_started++;
        } else {
            g_uart2_tx_stats.blocking_ok++;
        }
    } else if (status == HAL_BUSY) {
        g_uart2_tx_stats.busy++;
    } else {
        g_uart2_tx_stats.errors++;
        g_uart2_tx_stats.last_uart_error = HAL_UART_GetError(&huart1);
    }
}

int main(void)
{
    uint32_t last_send;

    uart = DiagUart_Init();
    last_send = HAL_GetTick() - TX_PERIOD_MS;

    while (1) {
        uint32_t now = HAL_GetTick();
        PollDma(now);
        if (!dma_pending && USARTIsReady(uart)) {
            USARTDispatchPending(0U);
        }
        if ((uint32_t)(now - last_send) >= TX_PERIOD_MS) {
            last_send = now;
            SendTestLine(now);
        }
        HAL_Delay(1U);
    }
}
