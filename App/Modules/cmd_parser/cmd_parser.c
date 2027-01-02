#include "cmd_parser.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

void CmdLine_Init(CmdLineBuffer_t* lb) {
    if (lb == NULL) {
        return;
    }
    lb->len      = 0U;
    lb->overflow = false;
    lb->buf[0]   = '\0';
}

bool Cmd_ParseLine(const char* line, Cmd_t* out_cmd) {
    if (line == NULL || out_cmd == NULL) {
        return false;
    }

    while (*line != '\0' && isspace((unsigned char)*line)) {
        line++;
    }
    if (*line == '\0') {
        return false;
    }

    const char* p = line;
    while (*p != '\0' && !isspace((unsigned char)*p)) {
        p++;
    }
    size_t key_len = (size_t)(p - line);

    CmdType_t type = CMD_NONE;
    if (key_len == 2U && strncmp(line, "kp", 2U) == 0) {
        type = CMD_SET_KP;
    } else if (key_len == 2U && strncmp(line, "ki", 2U) == 0) {
        type = CMD_SET_KI;
    } else if (key_len == 2U && strncmp(line, "kd", 2U) == 0) {
        type = CMD_SET_KD;
    } else if (key_len == 1U && strncmp(line, "t", 1U) == 0) {
        type = CMD_SET_TARGET;
    } else if (key_len == 4U && strncmp(line, "rate", 4U) == 0) {
        type = CMD_SET_RATE;
    } else {
        return false;
    }

    while (*p != '\0' && isspace((unsigned char)*p)) {
        p++;
    }
    if (*p == '\0') {
        return false;
    }

    char* endptr = NULL;
    float val    = strtof(p, &endptr);
    if (endptr == p || !isfinite(val)) {
        return false;
    }

    while (*endptr != '\0' && isspace((unsigned char)*endptr)) {
        endptr++;
    }
    if (*endptr != '\0') {
        return false;
    }

    out_cmd->type  = type;
    out_cmd->value = val;
    return true;
}

bool CmdLine_FeedByte(CmdLineBuffer_t* lb, uint8_t byte, Cmd_t* out_cmd) {
    if (lb == NULL || out_cmd == NULL) {
        return false;
    }

    if (byte == '\n' || byte == '\r') {
        if (lb->overflow) {
            lb->len      = 0U;
            lb->overflow = false;
            lb->buf[0]   = '\0';
            return false;
        }
        if (lb->len == 0U) {
            return false;
        }
        lb->buf[lb->len] = '\0';
        lb->len          = 0U;
        return Cmd_ParseLine(lb->buf, out_cmd);
    }

    if (lb->overflow) {
        return false;
    }

    if (lb->len + 1U >= sizeof(lb->buf)) {
        lb->overflow = true;
        lb->len      = 0U;
        return false;
    }

    lb->buf[lb->len++] = (char)byte;
    return false;
}
