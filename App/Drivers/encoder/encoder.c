#include "encoder.h"
#include <math.h>
#include <stddef.h>

bool Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim, uint32_t cpr)
{
    if (!enc || !htim || !htim->Instance || cpr == 0U) {
        return false;
    }

    QEI_Init(htim);

    enc->htim        = htim;
    enc->cpr         = cpr;
    enc->prev_cnt    = QEI_GetCount(htim);
    enc->total_ticks = 0;
    enc->angle_deg   = 0.0f;
    enc->omega_deg_s = 0.0f;
    enc->initialized = true;
    return true;
}

bool Encoder_Update(Encoder_t* enc, float dt_s)
{
    if (!enc || !enc->initialized || !enc->htim || enc->cpr == 0U) {
        return false;
    }

    uint16_t curr_cnt  = QEI_GetCount(enc->htim);
    int16_t  delta_cnt = (int16_t)(curr_cnt - enc->prev_cnt);

    enc->prev_cnt     = curr_cnt;
    enc->total_ticks += delta_cnt;

    float deg_per_tick = 360.0f / (float)enc->cpr;
    enc->angle_deg     = (float)enc->total_ticks * deg_per_tick;

    if (!isfinite(dt_s) || dt_s <= 0.0f) {
        enc->omega_deg_s = 0.0f;
        return false;
    }

    enc->omega_deg_s = ((float)delta_cnt * deg_per_tick) / dt_s;
    return true;
}

void Encoder_Reset(Encoder_t* enc)
{
    if (!enc || !enc->initialized || !enc->htim) {
        return;
    }

    enc->prev_cnt    = QEI_GetCount(enc->htim);
    enc->total_ticks = 0;
    enc->angle_deg   = 0.0f;
    enc->omega_deg_s = 0.0f;
}
