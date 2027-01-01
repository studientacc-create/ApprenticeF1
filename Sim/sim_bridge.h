#ifndef SIM_BRIDGE_H
#define SIM_BRIDGE_H

#include "sim_proto.h"
#include <stdbool.h>
#include <stdint.h>

#define SIM_BRIDGE_DEFAULT_PORT 9870U

typedef struct {
    void (*on_step_in)(const SimProto_StepIn_t* in, void* ctx);
    void (*on_step_out)(SimProto_StepOut_t* out, void* ctx);
    void (*on_reset)(void* ctx);
    void (*on_uart_rx)(const char* line, void* ctx);
    void* ctx;
} SimBridge_Callbacks_t;

typedef struct {
    uint16_t              port; /* 0 -> SIM_BRIDGE_DEFAULT_PORT (9870) */
    SimBridge_Callbacks_t cb;
} SimBridge_Config_t;

bool SimBridge_Start(const SimBridge_Config_t* cfg);

#endif /* SIM_BRIDGE_H */