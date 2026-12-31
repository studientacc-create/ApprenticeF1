#include "ema.h"
#include <math.h>
#include <stddef.h>

bool EMA_Init(EMA_t* ema, float alpha)
{
    if (!ema || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return false;
    }

    ema->alpha       = alpha;
    ema->value_deg_s = 0.0f;
    ema->initialized = true;
    ema->has_sample  = false;
    return true;
}

bool EMA_Update(EMA_t* ema, float sample_deg_s)
{
    if (!ema || !ema->initialized || !isfinite(sample_deg_s)) {
        return false;
    }

    if (!ema->has_sample) {
        ema->value_deg_s = sample_deg_s;
        ema->has_sample  = true;
    } else {
        ema->value_deg_s = (ema->alpha * sample_deg_s) +
                           ((1.0f - ema->alpha) * ema->value_deg_s);
    }
    return true;
}

void EMA_Reset(EMA_t* ema)
{
    if (!ema || !ema->initialized) {
        return;
    }

    ema->value_deg_s = 0.0f;
    ema->has_sample  = false;
}
