#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/**
 * @brief One PWM brushed motor instance
 */
typedef struct {
    TIM_HandleTypeDef* htim;
    uint32_t           channel; 
    float              effort; ///< last clamped command in [-1.0, +1.0]
} Motor_t;

void Motor_Init(Motor_t* motor, TIM_HandleTypeDef* htim, uint32_t channel);
void Motor_SetEffort(Motor_t* motor, float effort);

#endif /* MOTOR_H */