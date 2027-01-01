#include "uart_rx.h"
#include "mock_uart.h"

uint16_t UART_ReceiveBytes(UART_HandleTypeDef* huart, uint8_t* dst,
                           uint16_t max_len, uint32_t timeout_ms) {
    if (!huart || !huart->Instance) return 0U;
    return MockUART_Receive(huart->Instance, dst, max_len, timeout_ms);
}