#include "sim_bridge.h"
#include "sim_port.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static const osThreadAttr_t s_io_attr = {
    .name       = "SimBridgeIO",
    .stack_size = 4096U,
    .priority   = osPriorityRealtime,
};

static const osThreadAttr_t s_wait_attr = {
    .name       = "SimBridgeWait",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityLow - 1),
};

static SimBridge_Callbacks_t s_cb;
static int                   s_listen_fd = -1;
static bool                  s_started   = false;
static TaskHandle_t          s_io_task   = NULL;
static TaskHandle_t          s_wait_task = NULL;
static uint32_t              s_arm_ticks = 0U;

static bool send_all(int fd, const char* buf, size_t len) {
    size_t off = 0U;
    while (off < len) {
        ssize_t n = send(fd, buf + off, len - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += (size_t)n;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return false;
        }
    }
    return true;
}

static bool send_err(int fd, const char* reason, char* tx_buf, size_t tx_cap) {
    size_t n = 0U;
    if (!SimProto_EncodeErr(reason, tx_buf, tx_cap, &n)) {
        return false;
    }
    return send_all(fd, tx_buf, n);
}

static void WaiterTask(void* arg) {
    (void)arg;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        SimPort_ArmTicks(s_arm_ticks);
        (void)osDelay(s_arm_ticks);
        xTaskNotifyGive(s_io_task);
    }
}

static bool handle_line(int fd, const char* line, char* tx_buf, size_t tx_cap) {
    SimProto_Cmd_t cmd;
    if (!SimProto_DecodeCmd(line, &cmd)) {
        return send_err(fd, "bad_cmd", tx_buf, tx_cap);
    }

    size_t n = 0U;
    switch (cmd.op) {
        case SIM_PROTO_CMD_HELLO:
            if (cmd.version != SIM_PROTO_VERSION) {
                return send_err(fd, "bad_version", tx_buf, tx_cap);
            }
            if (!SimProto_EncodeOkVersion(SIM_PROTO_VERSION, tx_buf, tx_cap, &n)) {
                return false;
            }
            return send_all(fd, tx_buf, n);

        case SIM_PROTO_CMD_RESET:
            if (s_cb.on_reset) {
                s_cb.on_reset(s_cb.ctx);
            }
            if (!SimProto_EncodeOk(tx_buf, tx_cap, &n)) {
                return false;
            }
            return send_all(fd, tx_buf, n);

        case SIM_PROTO_CMD_UART_LINE:
            if (s_cb.on_uart_rx) {
                s_cb.on_uart_rx(cmd.uart_line, s_cb.ctx);
            }
            if (!SimProto_EncodeOk(tx_buf, tx_cap, &n)) {
                return false;
            }
            return send_all(fd, tx_buf, n);

        case SIM_PROTO_CMD_STEP: {
            if (s_cb.on_step_in) {
                s_cb.on_step_in(&cmd.step, s_cb.ctx);
            }

            if (cmd.step.ticks > 0U) {
                s_arm_ticks = cmd.step.ticks;
                xTaskNotifyGive(s_wait_task);
                (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            }

            SimProto_StepOut_t out = {0};
            if (s_cb.on_step_out) {
                s_cb.on_step_out(&out, s_cb.ctx);
            }
            out.t_ms = osKernelGetTickCount();

            if (!SimProto_EncodeAck(&out, tx_buf, tx_cap, &n)) {
                return send_err(fd, "encode_fail", tx_buf, tx_cap);
            }
            return send_all(fd, tx_buf, n);
        }
    }

    return send_err(fd, "bad_op", tx_buf, tx_cap);
}

static void LockstepTask(void* arg) {
    (void)arg;
    char rx_buf[SIM_PROTO_MAX_LINE];
    char tx_buf[SIM_PROTO_MAX_LINE];

    for (;;) {
        int cfd = accept(s_listen_fd, NULL, NULL);
        if (cfd < 0) {
            if (errno == EINTR) continue;
            break;
        }

        int nodelay = 1;
        (void)setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        size_t rx_len     = 0U;
        bool   rx_discard = false;
        bool   alive      = true;
        char   chunk[256];

        while (alive) {
            ssize_t n = recv(cfd, chunk, sizeof(chunk), 0);
            if (n == 0) break;
            if (n < 0) {
                if (errno == EINTR) continue;
                break;
            }

            for (ssize_t i = 0; i < n; ++i) {
                char c = chunk[i];
                if (c == '\r') continue;

                if (c == '\n') {
                    if (rx_discard) {
                        if (!send_err(cfd, "line_too_long", tx_buf, sizeof(tx_buf))) {
                            alive = false;
                            break;
                        }
                    } else if (rx_len > 0U) {
                        rx_buf[rx_len] = '\0';
                        if (!handle_line(cfd, rx_buf, tx_buf, sizeof(tx_buf))) {
                            alive = false;
                            break;
                        }
                    }
                    rx_len     = 0U;
                    rx_discard = false;
                } else if (!rx_discard) {
                    if (rx_len + 1U < sizeof(rx_buf)) {
                        rx_buf[rx_len++] = c;
                    } else {
                        rx_discard = true;
                    }
                }
            }
        }

        close(cfd);
    }
}

bool SimBridge_Start(const SimBridge_Config_t* cfg) {
    if (s_started) return false;

    uint16_t port = (cfg && cfg->port > 0U) ? cfg->port : SIM_BRIDGE_DEFAULT_PORT;
    s_cb = cfg ? cfg->cb : (SimBridge_Callbacks_t){0};

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        perror("sim_bridge: socket");
        return false;
    }

    int opt = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(fd, (const struct sockaddr*)&addr, sizeof(addr)) < 0 || listen(fd, 2) < 0) {
        perror("sim_bridge: bind/listen");
        close(fd);
        return false;
    }

    s_listen_fd = fd;
    s_started   = true;
    SimPort_SetLockstep(true);

    osThreadId_t waiter = osThreadNew(WaiterTask, NULL, &s_wait_attr);
    if (!waiter) {
        close(s_listen_fd);
        s_listen_fd = -1;
        s_started   = false;
        return false;
    }
    s_wait_task = (TaskHandle_t)waiter;

    osThreadId_t io = osThreadNew(LockstepTask, NULL, &s_io_attr);
    if (!io) {
        (void)osThreadTerminate(waiter);
        s_wait_task = NULL;
        close(s_listen_fd);
        s_listen_fd = -1;
        s_started   = false;
        return false;
    }
    s_io_task = (TaskHandle_t)io;
    return true;
}