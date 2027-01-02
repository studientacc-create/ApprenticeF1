#include "pid.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>

static bool approx_eq(float a, float b, float eps) {
    return fabsf(a - b) <= eps;
}

int main(void) {
    PID_Config_t cfg = {
        .kp = 1.0f,
        .ki = 0.5f,
        .kd = 0.2f,
        .out_min = -1.0f,
        .out_max = 1.0f
    };
    PID_State_t state;

    /* 1. Invalid init arguments */
    assert(!PID_Init(NULL, &state));
    assert(!PID_Init(&cfg, NULL));

    PID_Config_t bad_bounds = cfg;
    bad_bounds.out_min = 1.0f;
    bad_bounds.out_max = -1.0f;
    assert(!PID_Init(&bad_bounds, &state));

    PID_Config_t bad_nan = cfg;
    bad_nan.kp = NAN;
    assert(!PID_Init(&bad_nan, &state));

    /* 2. Valid init + invalid update guards */
    assert(PID_Init(&cfg, &state));
    assert(approx_eq(PID_Update(NULL, &state, 10.0f, 0.0f, 0.01f), 0.0f, 1e-6f));
    assert(approx_eq(PID_Update(&cfg, NULL, 10.0f, 0.0f, 0.01f), 0.0f, 1e-6f));
    assert(approx_eq(PID_Update(&cfg, &state, 10.0f, 0.0f, 0.0f), 0.0f, 1e-6f));
    assert(approx_eq(PID_Update(&cfg, &state, NAN, 0.0f, 0.01f), 0.0f, 1e-6f));

    /* 3. Zero derivative kick on target step */
    float u0 = PID_Update(&cfg, &state, 0.0f, 0.0f, 0.01f);
    assert(approx_eq(u0, 0.0f, 1e-6f));
    assert(approx_eq(state.last_d, 0.0f, 1e-6f));

    float u1 = PID_Update(&cfg, &state, 45.0f, 0.0f, 0.01f);
    assert(approx_eq(state.last_d, 0.0f, 1e-6f));
    assert(approx_eq(u1, 1.0f, 1e-6f)); /* saturated at out_max */

    /* 4. Anti-windup: integral must not grow while saturated high */
    float integral_before = state.integral;
    for (int k = 0; k < 10; k++) {
        (void)PID_Update(&cfg, &state, 45.0f, 0.0f, 0.01f);
    }
    assert(approx_eq(state.integral, integral_before, 1e-6f));

    /* 5. Derivative-on-measurement braking when arm moves */
    PID_Config_t d_only = { .kp = 0.0f, .ki = 0.0f, .kd = 0.1f, .out_min = -10.0f, .out_max = 10.0f };
    assert(PID_Init(&d_only, &state));
    (void)PID_Update(&d_only, &state, 0.0f, 0.0f, 0.1f);
    float ud = PID_Update(&d_only, &state, 0.0f, 10.0f, 0.1f); /* +100 deg/s -> -10.0f */
    assert(approx_eq(ud, -10.0f, 1e-5f));

    /* 6. Reset clears state without changing cfg */
    PID_Reset(&state);
    assert(!state.initialized);
    assert(approx_eq(state.integral, 0.0f, 1e-6f));

    return 0;
}
