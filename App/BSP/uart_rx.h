#ifndef UART_RX_H
#define UART_RX_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/**
 * @brief Thread-safe blocking byte-stream receiver (mimicks DMA + ring-buffer UART on STM32)
 * Blocks up to @p timeout_ms until at least 1 byte is available (use osWaitForever to wait indefinitely)
 * @return number of bytes copied into dst (0 on timeout or invalid args).
 */
uint16_t UART_ReceiveBytes(UART_HandleTypeDef* huart, uint8_t* dst,
                           uint16_t max_len, uint32_t timeout_ms);

#endif /* UART_RX_H */