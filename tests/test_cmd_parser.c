#include "cmd_parser.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static bool near_f(float a, float b) {
    return fabsf(a - b) <= 1e-5f;
}

int main(void) {
    Cmd_t cmd;

    assert(Cmd_ParseLine("kp 0.5", &cmd) && cmd.type == CMD_SET_KP && near_f(cmd.value, 0.5f));
    assert(Cmd_ParseLine("  ki   0.02 \r\n", &cmd) && cmd.type == CMD_SET_KI && near_f(cmd.value, 0.02f));
    assert(Cmd_ParseLine("kd 0.15", &cmd) && cmd.type == CMD_SET_KD && near_f(cmd.value, 0.15f));
    assert(Cmd_ParseLine("t -45.5", &cmd) && cmd.type == CMD_SET_TARGET && near_f(cmd.value, -45.5f));
    assert(Cmd_ParseLine("rate 0", &cmd) && cmd.type == CMD_SET_RATE && near_f(cmd.value, 0.0f));

    assert(!Cmd_ParseLine(NULL, &cmd));
    assert(!Cmd_ParseLine("kp 0.5", NULL));
    assert(!Cmd_ParseLine("", &cmd));
    assert(!Cmd_ParseLine("   ", &cmd));
    assert(!Cmd_ParseLine("foo 1.0", &cmd));
    assert(!Cmd_ParseLine("kp", &cmd));
    assert(!Cmd_ParseLine("kp abc", &cmd));
    assert(!Cmd_ParseLine("kp 1.2abc", &cmd));
    assert(!Cmd_ParseLine("kp nan", &cmd));
    assert(!Cmd_ParseLine("kp inf", &cmd));

    CmdLineBuffer_t lb;
    CmdLine_Init(&lb);
    const char* stream = "t 30\n";
    bool got = false;
    for (size_t i = 0; i < strlen(stream); i++) {
        got = CmdLine_FeedByte(&lb, (uint8_t)stream[i], &cmd);
        if (i + 1U < strlen(stream)) {
            assert(!got);
        }
    }
    assert(got && cmd.type == CMD_SET_TARGET && near_f(cmd.value, 30.0f));

    for (int i = 0; i < 100; i++) {
        assert(!CmdLine_FeedByte(&lb, 'x', &cmd));
    }
    assert(!CmdLine_FeedByte(&lb, '\n', &cmd));
    const char* next = "kd 0.3\n";
    for (size_t i = 0; i < strlen(next); i++) {
        got = CmdLine_FeedByte(&lb, (uint8_t)next[i], &cmd);
    }
    assert(got && cmd.type == CMD_SET_KD && near_f(cmd.value, 0.3f));

    return 0;
}
