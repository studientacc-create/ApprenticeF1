#include "sim_proto.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_tests_run = 0;
static int s_failures  = 0;

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            s_failures++;                                                         \
            return;                                                               \
        }                                                                         \
    } while (0)

#define RUN_TEST(fn)                                                              \
    do {                                                                          \
        s_tests_run++;                                                            \
        fn();                                                                     \
    } while (0)

static int approx_eq(float a, float b) {
    return fabsf(a - b) < 1e-4f;
}

static void test_decode_hello(void) {
    SimProto_Cmd_t cmd;
    CHECK(SimProto_DecodeCmd("H 1", &cmd));
    CHECK(cmd.op == SIM_PROTO_CMD_HELLO);
    CHECK(cmd.version == 1U);

    CHECK(!SimProto_DecodeCmd("H", &cmd));
    CHECK(!SimProto_DecodeCmd("H 1 extra", &cmd));
    CHECK(!SimProto_DecodeCmd("H -1", &cmd));
    CHECK(!SimProto_DecodeCmd("H abc", &cmd));
}

static void test_decode_reset(void) {
    SimProto_Cmd_t cmd;
    CHECK(SimProto_DecodeCmd("R", &cmd));
    CHECK(cmd.op == SIM_PROTO_CMD_RESET);

    CHECK(!SimProto_DecodeCmd("R 1", &cmd));
}

static void test_decode_uart_line(void) {
    SimProto_Cmd_t cmd;
    CHECK(SimProto_DecodeCmd("U kp 1.25", &cmd));
    CHECK(cmd.op == SIM_PROTO_CMD_UART_LINE);
    CHECK(strcmp(cmd.uart_line, "kp 1.25") == 0);

    CHECK(SimProto_DecodeCmd("U   t -45", &cmd));
    CHECK(cmd.op == SIM_PROTO_CMD_UART_LINE);
    CHECK(strcmp(cmd.uart_line, "t -45") == 0);

    CHECK(!SimProto_DecodeCmd("U", &cmd));
    CHECK(!SimProto_DecodeCmd("U   ", &cmd));

    char long_uart[SIM_PROTO_MAX_UART_LINE + 16U];
    long_uart[0] = 'U';
    long_uart[1] = ' ';
    memset(long_uart + 2, 'x', sizeof(long_uart) - 3U);
    long_uart[sizeof(long_uart) - 1U] = '\0';
    CHECK(!SimProto_DecodeCmd(long_uart, &cmd));
}

static void test_decode_step_valid(void) {
    SimProto_Cmd_t cmd;

    CHECK(SimProto_DecodeCmd("S 5", &cmd));
    CHECK(cmd.op == SIM_PROTO_CMD_STEP);
    CHECK(cmd.step.ticks == 5U);
    CHECK(!cmd.step.has_in_mask);
    CHECK(cmd.step.joint_count == 0U);

    CHECK(SimProto_DecodeCmd("S 0 in=0x05 j0=1.25,-3.5,0.5 future=ignored", &cmd));
    CHECK(cmd.step.ticks == 0U);
    CHECK(cmd.step.has_in_mask);
    CHECK(cmd.step.in_mask == 0x05U);
    CHECK(cmd.step.joint_count == 1U);
    CHECK(cmd.step.joints[0].id == 0U);
    CHECK(approx_eq(cmd.step.joints[0].pos, 1.25f));
    CHECK(approx_eq(cmd.step.joints[0].vel, -3.5f));
    CHECK(approx_eq(cmd.step.joints[0].eff, 0.5f));

    CHECK(SimProto_DecodeCmd("S 10 in=7 j0=0,0,0 j1=1,1,1 j2=2,2,2 j3=3,3,3", &cmd));
    CHECK(cmd.step.in_mask == 7U);
    CHECK(cmd.step.joint_count == SIM_PROTO_MAX_JOINTS);
}

static void test_decode_step_malformed(void) {
    SimProto_Cmd_t cmd;

    CHECK(!SimProto_DecodeCmd(NULL, &cmd));
    CHECK(!SimProto_DecodeCmd("S 5", NULL));
    CHECK(!SimProto_DecodeCmd("", &cmd));
    CHECK(!SimProto_DecodeCmd("   ", &cmd));
    CHECK(!SimProto_DecodeCmd("X 1", &cmd));
    CHECK(!SimProto_DecodeCmd("S", &cmd));
    CHECK(!SimProto_DecodeCmd("S -5", &cmd));
    CHECK(!SimProto_DecodeCmd("S +5", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 in=-1", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 in=xyz", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 j0=1,2", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 j0=1,2,3abc", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 j0=nan,0,0", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 j0=0,inf,0", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 j4=0,0,0", &cmd));
    CHECK(!SimProto_DecodeCmd("S 5 j0=0,0,0 j1=0,0,0 j2=0,0,0 j3=0,0,0 j0=0,0,0", &cmd));

    /* Oversized line (>= SIM_PROTO_MAX_LINE) */
    char long_line[SIM_PROTO_MAX_LINE + 8U];
    memset(long_line, 'a', sizeof(long_line) - 1U);
    long_line[sizeof(long_line) - 1U] = '\0';
    CHECK(!SimProto_DecodeCmd(long_line, &cmd));
}

static void test_encode_ack(void) {
    char buf[128];
    size_t len = 0U;

    SimProto_StepOut_t out = {
        .t_ms         = 42U,
        .has_out_mask = true,
        .out_mask     = 0x3U,
        .cmd_count    = 2U,
        .cmds = {
            { .id = 0U, .mode = SIM_PROTO_MODE_POS,    .target = 1.0f,  .eff_lim = 8.0f },
            { .id = 1U, .mode = SIM_PROTO_MODE_EFFORT, .target = -2.5f, .eff_lim = 5.0f },
        },
    };
    CHECK(SimProto_EncodeAck(&out, buf, sizeof(buf), &len));
    CHECK(len == strlen(buf));
    CHECK(buf[len - 1U] == '\n');
    CHECK(strcmp(buf, "A 42 out=0x3 m0=P,1.00000,8.00000 m1=E,-2.50000,5.00000\n") == 0);

    /* Rejects too-small buffer */
    char tiny[8];
    CHECK(!SimProto_EncodeAck(&out, tiny, sizeof(tiny), &len));

    /* Rejects non-finite float */
    SimProto_StepOut_t bad_f = out;
    bad_f.cmds[0].target = NAN;
    CHECK(!SimProto_EncodeAck(&bad_f, buf, sizeof(buf), &len));

    /* Rejects out-of-range actuator id */
    SimProto_StepOut_t bad_id = out;
    bad_id.cmds[0].id = SIM_PROTO_MAX_ACTUATORS;
    CHECK(!SimProto_EncodeAck(&bad_id, buf, sizeof(buf), &len));

    /* Rejects cmd_count > SIM_PROTO_MAX_ACTUATORS */
    SimProto_StepOut_t bad_cnt = out;
    bad_cnt.cmd_count = SIM_PROTO_MAX_ACTUATORS + 1U;
    CHECK(!SimProto_EncodeAck(&bad_cnt, buf, sizeof(buf), &len));
}

static void test_encode_misc(void) {
    char buf[64];
    size_t len = 0U;

    CHECK(SimProto_EncodeOk(buf, sizeof(buf), &len));
    CHECK(strcmp(buf, "OK\n") == 0 && len == 3U);

    CHECK(SimProto_EncodeOkVersion(1U, buf, sizeof(buf), &len));
    CHECK(strcmp(buf, "OK 1\n") == 0 && len == 5U);

    CHECK(SimProto_EncodeErr("bad_cmd", buf, sizeof(buf), &len));
    CHECK(strcmp(buf, "ERR bad_cmd\n") == 0);

    CHECK(SimProto_EncodeErr(NULL, buf, sizeof(buf), &len));
    CHECK(strcmp(buf, "ERR error\n") == 0);

    char tiny[2];
    CHECK(!SimProto_EncodeOk(tiny, sizeof(tiny), &len));
}

int main(void) {
    RUN_TEST(test_decode_hello);
    RUN_TEST(test_decode_reset);
    RUN_TEST(test_decode_uart_line);
    RUN_TEST(test_decode_step_valid);
    RUN_TEST(test_decode_step_malformed);
    RUN_TEST(test_encode_ack);
    RUN_TEST(test_encode_misc);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}