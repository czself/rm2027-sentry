#ifndef DIAG_UART_H
#define DIAG_UART_H

#include "bsp_usart.h"

extern uint32_t uart_ack_errors;
USARTInstance *DiagUart_Init(void);

#endif
