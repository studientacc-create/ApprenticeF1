/**
 * @file encoder.h
 * @brief Quadrature encoder driver for angle and angular velocity.
 *
 * Units:
 * - angle_deg: degrees
 * - omega_deg_s: degrees per second
 * - dt_s: seconds
 *
 * Preconditions & Assumptions:
 * - Call Encoder_Init() with valid pointers and cpr > 0 before Encoder_Update().
 * - Timer counter is 16-bit unsigned (0..65535); consecutive reads must be less
 *   than 32767 counts apart (~2880 deg at 4096 CPR) so direction does not alias.
 * - Accumulated ticks use int64_t to avoid multi-turn overflow.
 *
 * Invalid Inputs:
 * - NULL pointers or uninitialized structs safely return false / do nothing.
 * - cpr == 0 fails Encoder_Init() and returns false.
 * - dt_s <= 0.0f or NaN/Inf still updates angle_deg, sets omega_deg_s = 0.0f,
 *   and returns false.
 */

#ifndef ENCODER_H
#define ENCODER_H

#include "qei.h"
#include <stdbool.h>
#include <stdint.h>

#define ENCODER_DEFAULT_CPR 4096U

typedef struct {
    TIM_HandleTypeDef* htim;
    uint32_t           cpr;
    uint16_t           prev_cnt;
    int64_t            total_ticks;
    float              angle_deg;
    float              omega_deg_s;
    bool               initialized;
} Encoder_t;

/**
 * @brief Initialize QEI timer and reset encoder state.
 * @param enc  Encoder instance to initialize.
 * @param htim STM32 timer handle in encoder mode.
 * @param cpr  Counts per revolution (must be > 0).
 * @return true on success, false if inputs are invalid.
 */
bool Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim, uint32_t cpr);

/**
 * @brief Update angle_deg and omega_deg_s from the latest timer count.
 * @param enc  Initialized encoder instance.
 * @param dt_s Elapsed time since last update in seconds (must be > 0).
 * @return true if updated cleanly, false if uninitialized or dt_s is invalid.
 */
bool Encoder_Update(Encoder_t* enc, float dt_s);

/**
 * @brief Zero accumulated ticks, angle_deg, and omega_deg_s at current position.
 * @param enc Initialized encoder instance.
 */
void Encoder_Reset(Encoder_t* enc);

#endif /* ENCODER_H */
