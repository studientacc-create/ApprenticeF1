#ifndef MOCK_UART_H
#define MOCK_UART_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

void     MockUART_Init(void);
void     MockUART_PushRxLine(const UART_TypeDef* uart, const char* line);
uint16_t MockUART_Receive(const UART_TypeDef* uart, uint8_t* dst,
                          uint16_t max_len, uint32_t timeout_ms);

#endif /* MOCK_UART_H */