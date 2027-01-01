#include "ema.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>

static bool approx_eq(float a, float b, float tol) {
    return fabsf(a - b) <= tol;
}

int main(void) {
    EMA_t f;

    /* Invalid init */
    assert(!EMA_Init(NULL, 0.5f));
    assert(!EMA_Init(&f, 0.0f));
    assert(!EMA_Init(&f, -0.1f));
    assert(!EMA_Init(&f, 1.5f));
    assert(!EMA_Init(&f, NAN));
    assert(!EMA_Init(&f, INFINITY));

    /* Valid init & pre-sample state */
    assert(EMA_Init(&f, 0.5f));
    assert(isnan(EMA_Value(&f)));

    /* First sample seeds the filter directly */
    assert(approx_eq(EMA_Update(&f, 10.0f), 10.0f, 1e-5f));
    assert(approx_eq(EMA_Value(&f), 10.0f, 1e-5f));

    /* Step response & convergence toward 20.0f */
    assert(approx_eq(EMA_Update(&f, 20.0f), 15.0f, 1e-5f));
    for (int i = 0; i < 30; ++i) {
        (void)EMA_Update(&f, 20.0f);
    }
    assert(approx_eq(EMA_Value(&f), 20.0f, 1e-4f));

    /* NaN/Inf sample is ignored without corrupting state */
    assert(approx_eq(EMA_Update(&f, NAN), 20.0f, 1e-4f));
    assert(approx_eq(EMA_Update(&f, INFINITY), 20.0f, 1e-4f));

    /* Reset clears initialized flag */
    EMA_Reset(&f);
    assert(isnan(EMA_Value(&f)));
    assert(isnan(EMA_Update(&f, NAN)));
    assert(isnan(EMA_Update(NULL, 5.0f)));

    /* Re-seeding after reset works */
    assert(approx_eq(EMA_Update(&f, -4.0f), -4.0f, 1e-5f));

    return 0;
}
