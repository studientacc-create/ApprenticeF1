#include "mock_uart.h"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "cmsis_os2.h"

#include <string.h>

#define MOCK_UART_RX_CAP 256U

static StreamBufferHandle_t s_rx_sb = NULL;

void MockUART_Init(void) {
    if (s_rx_sb == NULL) {
        s_rx_sb = xStreamBufferCreate(MOCK_UART_RX_CAP, 1U);
    }
}

void MockUART_PushRxLine(const UART_TypeDef* uart, const char* line) {
    if (uart != USART1 || !line || !s_rx_sb) return;

    size_t len = strlen(line);
    if (len > 0U) {
        (void)xStreamBufferSend(s_rx_sb, line, len, 0U);
    }
    const char nl = '\n';
    (void)xStreamBufferSend(s_rx_sb, &nl, 1U, 0U);
}

uint16_t MockUART_Receive(const UART_TypeDef* uart, uint8_t* dst,
                          uint16_t max_len, uint32_t timeout_ms) {
    if (uart != USART1 || !dst || max_len == 0U || !s_rx_sb) return 0U;

    TickType_t wait_ticks = (timeout_ms == osWaitForever)
                              ? portMAX_DELAY
                              : pdMS_TO_TICKS(timeout_ms);

    size_t got = xStreamBufferReceive(s_rx_sb, dst, (size_t)max_len, wait_ticks);
    return (uint16_t)got;
}