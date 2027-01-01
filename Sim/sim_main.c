#include "app_main.h"
#include "sim_bridge.h"
#include "sim_plant.h"
#include "sim_port.h"
#include "cmsis_os2.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint16_t s_port = SIM_BRIDGE_DEFAULT_PORT;

static const osThreadAttr_t s_boot_attr = {
    .name       = "SimBoot",
    .stack_size = 2048U,
    .priority   = osPriorityNormal,
};

static void on_step_in(const SimProto_StepIn_t* in, void* ctx) {
    (void)ctx;
    Plant_OnStepIn(in);
}

static void on_step_out(SimProto_StepOut_t* out, void* ctx) {
    (void)ctx;
    Plant_OnStepOut(out);
}

static void on_reset(void* ctx) {
    (void)ctx;
    Plant_Reset();
}

static void on_uart_rx(const char* line, void* ctx) {
    (void)ctx;
    Plant_OnUartRx(line);
}

static void BootTask(void* arg) {
    (void)arg;

    Plant_Init();
    App_Init();

    const SimBridge_Config_t cfg = {
        .port = s_port,
        .cb = {
            .on_step_in  = on_step_in,
            .on_step_out = on_step_out,
            .on_reset    = on_reset,
            .on_uart_rx  = on_uart_rx,
            .ctx         = NULL,
        },
    };
    if (!SimBridge_Start(&cfg)) {
        fprintf(stderr, "sim_app: failed to start SimBridge on port %u\n", s_port);
        fflush(stderr);
        abort();
    }

    printf("sim_app listening on TCP 0.0.0.0:%u\n", s_port);
    fflush(stdout);

    for (;;) {
        (void)osDelay(1000U);
    }
}

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            s_port = (uint16_t)atoi(argv[++i]);
        }
    }

    SimPort_SetLockstep(true);
    osKernelInitialize();

    if (!osThreadNew(BootTask, NULL, &s_boot_attr)) {
        fprintf(stderr, "sim_app: failed to create BootTask\n");
        return 1;
    }

    osKernelStart();
    return 1;
}