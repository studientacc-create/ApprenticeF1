#include "sim_plant.h"
#include "mock_gpio.h"
#include "mock_qei.h"
#include "mock_uart.h"
#include "sim_motor.h"

#include <math.h>
#include <stdint.h>

#define PLANT_LIMIT_SWITCH_RAD  1.3089969f   /* +/-75 deg orange markers in scene_pid_arm.xml */
#define PLANT_MAX_TORQUE_NM     6.0f         /* matches scene_pid_arm.xml forcerange */
#define PLANT_ENC_CPR           4096.0f
#define PLANT_TWO_PI            6.28318530717958647692f
#define PLANT_MOVING_VEL_RPM    1.0f

static uint8_t s_dither_phase = 0U;

void Plant_Init(void) {
    MockGPIO_Reset();
    MockQEI_Reset();
    MockUART_Init();
    SimMotor_Reset();

    (void)MockGPIO_BindOutput(GPIOC, GPIO_PIN_13, "led_0");   /* green: active */
    (void)MockGPIO_BindOutput(GPIOA, GPIO_PIN_1,  "led_1");   /* red: safety/fault */
    (void)MockGPIO_BindInput(GPIOB,  GPIO_PIN_0,  "btn_0");   /* cycle target */
}

void Plant_Reset(void) {
    SimMotor_Reset();
    MockQEI_Reset();
    MockGPIO_SetExternal(GPIOB, GPIO_PIN_1, false);
    s_dither_phase = 0U;
}

void Plant_OnStepIn(const SimProto_StepIn_t* in) {
    if (!in) return;

    if (in->has_in_mask) {
        MockGPIO_ApplyInputMask(in->in_mask & 0x01U);
    }

    if (in->joint_count == 0U || in->joints[0].id != 0U) {
        return;
    }

    float pos_rad = in->joints[0].pos;
    float vel_rpm = in->joints[0].vel;

    MockGPIO_SetExternal(GPIOB, GPIO_PIN_1, fabsf(pos_rad) >= PLANT_LIMIT_SWITCH_RAD);

    static const int32_t k_dither[4] = { 0, 1, 0, -1 };
    int32_t jitter = 0;
    if (fabsf(vel_rpm) > PLANT_MOVING_VEL_RPM) {
        jitter = k_dither[s_dither_phase++ & 0x03U];
    }

    float   ticks_f = (pos_rad / PLANT_TWO_PI) * PLANT_ENC_CPR;
    int32_t ticks_i = (int32_t)lroundf(ticks_f) + jitter;
    MockQEI_SetCount(TIM3, (uint16_t)ticks_i);
}

void Plant_OnStepOut(SimProto_StepOut_t* out) {
    if (!out) return;
    out->has_out_mask = true;
    out->out_mask     = MockGPIO_ReadOutputMask();

    float norm_effort = 0.0f;
    if (SimMotor_GetEffort(&norm_effort)) {
        out->cmd_count       = 1U;
        out->cmds[0].id      = 0U;
        out->cmds[0].mode    = SIM_PROTO_MODE_EFFORT;
        out->cmds[0].target  = norm_effort * PLANT_MAX_TORQUE_NM;
        out->cmds[0].eff_lim = PLANT_MAX_TORQUE_NM;
    }
}

void Plant_OnUartRx(const char* line) {
    MockUART_PushRxLine(USART1, line);
}