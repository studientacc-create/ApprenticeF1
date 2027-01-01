#ifndef EMA_H
#define EMA_H

#include <stdbool.h>

/** @brief First-order Exponential Moving Average (EMA) filter state. */
typedef struct {
    float alpha;       /**< Smoothing factor in (0.0f, 1.0f]. */
    float value;       /**< Current filtered output value. */
    bool  initialized; /**< True once the first valid sample has been seeded. */
} EMA_t;

/** @brief Initialize EMA filter; returns false if ema is NULL or alpha not in (0, 1]. */
bool  EMA_Init(EMA_t* ema, float alpha);

/** @brief Reset filter state so the next valid sample re-seeds the output. */
void  EMA_Reset(EMA_t* ema);

/** @brief Update filter with a new sample and return the filtered value (or NAN on invalid input). */
float EMA_Update(EMA_t* ema, float sample);

/** @brief Return the current filtered value (or NAN if ema is NULL or uninitialized). */
float EMA_Value(const EMA_t* ema);

#endif /* EMA_H */
