#ifndef SIM_PLANT_H
#define SIM_PLANT_H

#include "sim_proto.h"

void Plant_Init(void);
void Plant_Reset(void);
void Plant_OnStepIn(const SimProto_StepIn_t* in);
void Plant_OnStepOut(SimProto_StepOut_t* out);
void Plant_OnUartRx(const char* line);

#endif /* SIM_PLANT_H */