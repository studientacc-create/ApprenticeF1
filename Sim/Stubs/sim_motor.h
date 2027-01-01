#ifndef SIM_MOTOR_H
#define SIM_MOTOR_H

#include <stdbool.h>

void SimMotor_Reset(void);
bool SimMotor_GetEffort(float* out_norm_effort);

#endif /* SIM_MOTOR_H */