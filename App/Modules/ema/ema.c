#include "ema.h"
#include <math.h>
#include <stddef.h>

bool EMA_Init(EMA_t* ema, float alpha) {
    if (ema == NULL || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return false;
    }
    ema->alpha       = alpha;
    ema->value       = 0.0f;
    ema->initialized = false;
    return true;
}

void EMA_Reset(EMA_t* ema) {
    if (ema == NULL) {
        return;
    }
    ema->value       = 0.0f;
    ema->initialized = false;
}

float EMA_Update(EMA_t* ema, float sample) {
    if (ema == NULL) {
        return NAN;
    }
    if (!isfinite(sample)) {
        return ema->initialized ? ema->value : NAN;
    }
    if (!ema->initialized) {
        ema->value       = sample;
        ema->initialized = true;
    } else {
        ema->value = ema->alpha * sample + (1.0f - ema->alpha) * ema->value;
    }
    return ema->value;
}

float EMA_Value(const EMA_t* ema) {
    if (ema == NULL || !ema->initialized) {
        return NAN;
    }
    return ema->value;
}
