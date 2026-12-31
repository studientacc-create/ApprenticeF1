/**
 * @file ema.h
 * @brief Exponential Moving Average (EMA) low-pass filter.
 *
 * Units:
 * - Sample values (x_deg_s, y_deg_s) are caller-defined (e.g., degrees/second).
 * - alpha is unitless in the range (0.0f, 1.0f].
 *
 * Preconditions & Assumptions:
 * - Call EMA_Init() with a valid pointer and 0.0f < alpha <= 1.0f before EMA_Update().
 * - First valid sample seeds the filter output directly (y[0] = x[0]) to avoid startup lag.
 *
 * Invalid Inputs:
 * - NULL pointer or alpha <= 0.0f, alpha > 1.0f, or NaN/Inf fails EMA_Init() and returns false.
 * - Non-finite input (NaN/Inf) passed to EMA_Update() is ignored (previous output preserved) and returns false.
 */

#ifndef EMA_H
#define EMA_H

#include <stdbool.h>

typedef struct {
    float alpha;
    float value_deg_s;
    bool  initialized;
    bool  has_sample;
} EMA_t;

/**
 * @brief Initialize EMA filter state with a smoothing factor.
 * @param ema Filter instance to initialize.
 * @param alpha Smoothing factor in (0.0f, 1.0f] (smaller = smoother, larger = faster response).
 * @return true on success, false if ema is NULL or alpha is outside (0.0f, 1.0f].
 */
bool EMA_Init(EMA_t* ema, float alpha);

/**
 * @brief Update filter with a new sample.
 * @param ema Initialized EMA filter instance.
 * @param sample_deg_s New input sample (must be finite).
 * @return true on success, false if uninitialized or sample_deg_s is NaN/Inf.
 */
bool EMA_Update(EMA_t* ema, float sample_deg_s);

/**
 * @brief Reset filter sample history while keeping configured alpha.
 * @param ema Initialized EMA filter instance.
 */
void EMA_Reset(EMA_t* ema);

#endif /* EMA_H */
