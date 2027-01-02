#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** @brief Parsed live-tuning command types. */
typedef enum {
    CMD_NONE = 0,
    CMD_SET_KP,
    CMD_SET_KI,
    CMD_SET_KD,
    CMD_SET_TARGET,
    CMD_SET_RATE
} CmdType_t;

/** @brief Parsed command key and float value. */
typedef struct {
    CmdType_t type;
    float     value;
} Cmd_t;

/** @brief Incremental line accumulator for chunked UART RX streams. */
typedef struct {
    char   buf[64];
    size_t len;
    bool   overflow;
} CmdLineBuffer_t;

/** @brief Reset line buffer state. */
void CmdLine_Init(CmdLineBuffer_t* lb);

/** @brief Parse one null-terminated line ("kp 0.5", "t -30", "rate 0"); returns false on invalid input. */
bool Cmd_ParseLine(const char* line, Cmd_t* out_cmd);

/** @brief Feed 1 byte from UART; returns true and populates @p out_cmd on newline when valid. */
bool CmdLine_FeedByte(CmdLineBuffer_t* lb, uint8_t byte, Cmd_t* out_cmd);

#endif /* CMD_PARSER_H */
