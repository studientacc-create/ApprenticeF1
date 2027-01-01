#include "sim_proto.h"

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool parse_u32(const char* s, int base, uint32_t* out) {
    if (!s || *s == '\0' || *s == '-' || *s == '+') return false;
    errno = 0;
    char* end = NULL;
    unsigned long val = strtoul(s, &end, base);
    if (errno != 0 || end == s || *end != '\0' || val > 0xFFFFFFFFUL) {
        return false;
    }
    *out = (uint32_t)val;
    return true;
}

static char mode_to_char(SimProto_MotorMode_t mode) {
    switch (mode) {
        case SIM_PROTO_MODE_POS:    return 'P';
        case SIM_PROTO_MODE_VEL:    return 'V';
        case SIM_PROTO_MODE_EFFORT: return 'E';
        case SIM_PROTO_MODE_IDLE:
        default:                    return 'I';
    }
}

static bool append_fmt(char* buf, size_t cap, size_t* off, const char* fmt, ...) {
    if (*off >= cap) return false;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + *off, cap - *off, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= cap - *off) {
        return false;
    }
    *off += (size_t)n;
    return true;
}

static bool parse_joint_token(const char* tok, SimProto_StepIn_t* step) {
    const char* eq = strchr(tok, '=');
    if (!eq) return false;

    /* Extract id between 'j' and '=' */
    char id_buf[16];
    size_t id_len = (size_t)(eq - (tok + 1));
    if (id_len == 0U || id_len >= sizeof(id_buf)) return false;
    memcpy(id_buf, tok + 1, id_len);
    id_buf[id_len] = '\0';

    uint32_t id = 0U;
    if (!parse_u32(id_buf, 10, &id) || id >= SIM_PROTO_MAX_JOINTS) return false;
    if (step->joint_count >= SIM_PROTO_MAX_JOINTS) return false;

    float pos = 0.0f, vel = 0.0f, eff = 0.0f;
    char extra = '\0';
    if (sscanf(eq + 1, "%f,%f,%f%c", &pos, &vel, &eff, &extra) != 3) return false;
    if (!isfinite(pos) || !isfinite(vel) || !isfinite(eff)) return false;

    step->joints[step->joint_count++] = (SimProto_JointFb_t){
        .id  = (uint8_t)id,
        .pos = pos,
        .vel = vel,
        .eff = eff,
    };
    return true;
}

bool SimProto_DecodeCmd(const char* line, SimProto_Cmd_t* out) {
    if (!line || !out) return false;
    memset(out, 0, sizeof(*out));

    size_t len = strlen(line);
    if (len == 0U || len >= SIM_PROTO_MAX_LINE) return false;

    /* Preserve raw spacing for UART CLI lines: "U <payload>" */
    if (line[0] == 'U' && (line[1] == ' ' || line[1] == '\t')) {
        const char* p = line + 1;
        while (*p == ' ' || *p == '\t') {
            ++p;
        }
        size_t ulen = strlen(p);
        if (ulen == 0U || ulen >= SIM_PROTO_MAX_UART_LINE) return false;
        memcpy(out->uart_line, p, ulen + 1U);
        out->op = SIM_PROTO_CMD_UART_LINE;
        return true;
    }

    char work[SIM_PROTO_MAX_LINE];
    memcpy(work, line, len + 1U);

    char* save = NULL;
    char* tok = strtok_r(work, " \t", &save);
    if (!tok) return false;

    if (strcmp(tok, "H") == 0) {
        char* ver_tok = strtok_r(NULL, " \t", &save);
        if (!parse_u32(ver_tok, 10, &out->version)) return false;
        if (strtok_r(NULL, " \t", &save) != NULL) return false;
        out->op = SIM_PROTO_CMD_HELLO;
        return true;
    }

    if (strcmp(tok, "R") == 0) {
        if (strtok_r(NULL, " \t", &save) != NULL) return false;
        out->op = SIM_PROTO_CMD_RESET;
        return true;
    }

    if (strcmp(tok, "S") == 0) {
        char* ticks_tok = strtok_r(NULL, " \t", &save);
        if (!parse_u32(ticks_tok, 10, &out->step.ticks)) return false;

        while ((tok = strtok_r(NULL, " \t", &save)) != NULL) {
            if (strncmp(tok, "in=", 3) == 0) {
                if (!parse_u32(tok + 3, 0, &out->step.in_mask)) return false;
                out->step.has_in_mask = true;
            } else if (tok[0] == 'j' && strchr(tok, '=') != NULL) {
                if (!parse_joint_token(tok, &out->step)) return false;
            }
            /* Unknown key=val tokens are ignored for forward compatibility */
        }

        out->op = SIM_PROTO_CMD_STEP;
        return true;
    }

    return false;
}

bool SimProto_EncodeAck(const SimProto_StepOut_t* out, char* buf, size_t cap, size_t* out_len) {
    if (!out || !buf || cap == 0U || !out_len) return false;
    if (out->cmd_count > SIM_PROTO_MAX_ACTUATORS) return false;

    size_t off = 0U;
    if (!append_fmt(buf, cap, &off, "A %u", (unsigned)out->t_ms)) return false;

    if (out->has_out_mask) {
        if (!append_fmt(buf, cap, &off, " out=0x%x", (unsigned)out->out_mask)) return false;
    }

    for (uint8_t i = 0U; i < out->cmd_count; ++i) {
        const SimProto_ActuatorCmd_t* c = &out->cmds[i];
        if (c->id >= SIM_PROTO_MAX_ACTUATORS) return false;
        if (!isfinite(c->target) || !isfinite(c->eff_lim)) return false;
        if (!append_fmt(buf, cap, &off, " m%u=%c,%.5f,%.5f",
                        (unsigned)c->id, mode_to_char(c->mode),
                        (double)c->target, (double)c->eff_lim)) {
            return false;
        }
    }

    if (!append_fmt(buf, cap, &off, "\n")) return false;
    *out_len = off;
    return true;
}

bool SimProto_EncodeOk(char* buf, size_t cap, size_t* out_len) {
    if (!buf || cap == 0U || !out_len) return false;
    size_t off = 0U;
    if (!append_fmt(buf, cap, &off, "OK\n")) return false;
    *out_len = off;
    return true;
}

bool SimProto_EncodeOkVersion(uint32_t version, char* buf, size_t cap, size_t* out_len) {
    if (!buf || cap == 0U || !out_len) return false;
    size_t off = 0U;
    if (!append_fmt(buf, cap, &off, "OK %u\n", (unsigned)version)) return false;
    *out_len = off;
    return true;
}

bool SimProto_EncodeErr(const char* reason, char* buf, size_t cap, size_t* out_len) {
    if (!buf || cap == 0U || !out_len) return false;
    size_t off = 0U;
    if (!append_fmt(buf, cap, &off, "ERR %s\n", reason ? reason : "error")) return false;
    *out_len = off;
    return true;
}