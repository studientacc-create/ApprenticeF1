#ifndef PID_H
#define PID_H

#include <stdbool.h>

/** @brief Tunable PID gains and output saturation limits. */
typedef struct {
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
}
PID_Config_t;

/** @brief Runtime PID state updated each control step. */
typedef struct {
    float integral;
    float prev_measurement;
    bool initialized;
    float last_p;
    float last_i;
    float last_d;
}
PID_State_t;

/** @brief Validate config and initialize runtime state; returns false on invalid inputs. */
bool PID_Init (const PID_Config_t* cfg, PID_State_t* state); 

/** @brief Clear integral and history without modifying tuned gains. */
void PID_Reset(PID_State_t* state);

/** @brief Compute clamped PID output using derivative-on-measurement and anti-windup (returns 0.0f on invalid input). */
float PID_Update(const PID_Config_t* cfg, PID_State_t* state, float target, float measurement, float dt_s);


#endif  /* PID_H */