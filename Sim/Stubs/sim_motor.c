/* Sim/Stubs/sim_motor.c */
#include "sim_motor.h"
#include "motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

static float s_effort = 0.0f;
static bool  s_active = false;

static float clamp_norm(float v) {
    if (v < -1.0f) return -1.0f;
    if (v >  1.0f) return  1.0f;
    return v;
}

void SimMotor_Reset(void) {
    taskENTER_CRITICAL();
    s_effort = 0.0f;
    s_active = false;
    taskEXIT_CRITICAL();
}

bool SimMotor_GetEffort(float* out_norm_effort) {
    if (!out_norm_effort) return false;
    taskENTER_CRITICAL();
    bool active = s_active;
    if (active) {
        *out_norm_effort = s_effort;
    }
    taskEXIT_CRITICAL();
    return active;
}

void Motor_Init(Motor_t* motor, TIM_HandleTypeDef* htim, uint32_t channel) {
    if (!motor) return;
    motor->htim    = htim;
    motor->channel = channel;
    motor->effort  = 0.0f;

    taskENTER_CRITICAL();
    s_effort = 0.0f;
    s_active = true;
    taskEXIT_CRITICAL();
}

void Motor_SetEffort(Motor_t* motor, float effort) {
    if (!motor || !isfinite(effort)) return;
    float clamped = clamp_norm(effort);
    motor->effort = clamped;

    taskENTER_CRITICAL();
    s_effort = clamped;
    s_active = true;
    taskEXIT_CRITICAL();
}