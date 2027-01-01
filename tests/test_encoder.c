#include "encoder.h"
#include "mock_qei_sync.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

extern TIM_TypeDef mock_tim_ports[4];

static int approx(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

int main(void)
{
    TestQEI_Reset();
    TIM_HandleTypeDef htim = { .Instance = &mock_tim_ports[2] };
    Encoder_t enc = { 0 };

    assert(!Encoder_Init(NULL, &htim, 4096U));
    assert(!Encoder_Init(&enc, NULL, 4096U));
    assert(!Encoder_Init(&enc, &htim, 0U));
    assert(!Encoder_Update(&enc, 0.01f));

    assert(Encoder_Init(&enc, &htim, 4096U));
    assert(!Encoder_Update(&enc, 0.0f));
    assert(!Encoder_Update(&enc, -0.05f));
    assert(!Encoder_Update(&enc, NAN));
    assert(approx(enc.omega_deg_s, 0.0f, 1e-5f));

    TestQEI_SetCount(htim.Instance, 64512U);
    assert(Encoder_Update(&enc, 0.5f));
    assert(enc.total_ticks == -1024);
    assert(approx(enc.angle_deg, -90.0f, 1e-3f));
    assert(approx(enc.omega_deg_s, -180.0f, 1e-2f));

    TestQEI_SetCount(htim.Instance, 1024U);
    assert(Encoder_Update(&enc, 1.0f));
    assert(enc.total_ticks == 1024);
    assert(approx(enc.angle_deg, 90.0f, 1e-3f));
    assert(approx(enc.omega_deg_s, 180.0f, 1e-2f));

    Encoder_Reset(&enc);
    assert(enc.total_ticks == 0);
    assert(approx(enc.angle_deg, 0.0f, 1e-5f));

    printf("test_encoder passed\n");
    return 0;
}
