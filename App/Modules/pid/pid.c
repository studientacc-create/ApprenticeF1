#include "pid.h"
#include <math.h>
#include <stddef.h>

static bool pid_config_valid(const PID_Config_t* cfg) {
    if (cfg == NULL) {
        return false;
    }
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
        !isfinite(cfg->out_min) || !isfinite(cfg->out_max)) {
        return false;
    }
    return cfg->out_min < cfg->out_max;
}

bool PID_Init(const PID_Config_t* cfg, PID_State_t* state) {
    if (!pid_config_valid(cfg) || state == NULL) {
        return false;
    }
    PID_Reset(state);
    return true;
}

void PID_Reset(PID_State_t* state) {
    if (state == NULL) {
        return;
    }
    state->integral         = 0.0f;
    state->prev_measurement = 0.0f;
    state->initialized      = false;
    state->last_p           = 0.0f;
    state->last_i           = 0.0f;
    state->last_d           = 0.0f;
}

float PID_Update(const PID_Config_t* cfg, PID_State_t* state,
                 float target, float measurement, float dt_s) {
    if (!pid_config_valid(cfg) || state == NULL ||
        !isfinite(target) || !isfinite(measurement) ||
        !isfinite(dt_s) || dt_s <= 0.0f) {
        return 0.0f;
    }

    float error = target - measurement;
    float p     = cfg->kp * error;

    float d = 0.0f;
    if (!state->initialized) {
        state->initialized = true;
    } else {
        d = -cfg->kd * ((measurement - state->prev_measurement) / dt_s);
    }

    float new_integral = state->integral + (cfg->ki * error * dt_s);
    float unsat        = p + new_integral + d;
    bool sat_high      = (unsat > cfg->out_max) && (error > 0.0f);
    bool sat_low       = (unsat < cfg->out_min) && (error < 0.0f);

    if (!sat_high && !sat_low) {
        state->integral = new_integral;
    }

    float out = p + state->integral + d;
    if (out > cfg->out_max) {
        out = cfg->out_max;
    } else if (out < cfg->out_min) {
        out = cfg->out_min;
    }

    state->prev_measurement = measurement;
    state->last_p           = p;
    state->last_i           = state->integral;
    state->last_d           = d;
    return out;
}
