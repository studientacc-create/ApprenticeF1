#include "ema.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static int approx(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

int main(void)
{
    EMA_t ema = { 0 };

    /* Invalid alpha / NULL / uninitialized checks */
    assert(!EMA_Init(NULL, 0.25f));
    assert(!EMA_Init(&ema, 0.0f));
    assert(!EMA_Init(&ema, -0.1f));
    assert(!EMA_Init(&ema, 1.01f));
    assert(!EMA_Init(&ema, NAN));
    assert(!EMA_Init(&ema, INFINITY));
    assert(!EMA_Update(&ema, 10.0f));

    /* Valid initialization & first-sample seeding */
    assert(EMA_Init(&ema, 0.25f));
    assert(EMA_Update(&ema, 100.0f));
    assert(approx(ema.value_deg_s, 100.0f, 1e-5f));

    /* Non-finite sample ignored without corrupting filter state */
    assert(!EMA_Update(&ema, NAN));
    assert(!EMA_Update(&ema, INFINITY));
    assert(approx(ema.value_deg_s, 100.0f, 1e-5f));

    /* Step response & convergence toward 0.0f */
    for (int i = 0; i < 60; i++) {
        assert(EMA_Update(&ema, 0.0f));
    }
    assert(approx(ema.value_deg_s, 0.0f, 1e-4f));

    /* Reset clears history while keeping alpha */
    EMA_Reset(&ema);
    assert(!ema.has_sample);
    assert(approx(ema.value_deg_s, 0.0f, 1e-5f));
    assert(EMA_Update(&ema, 42.0f));
    assert(approx(ema.value_deg_s, 42.0f, 1e-5f));

    printf("test_ema passed\n");
    return 0;
}
