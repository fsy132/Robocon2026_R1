#ifndef CLAW_ASSEMBLY_CONTROL_H
#define CLAW_ASSEMBLY_CONTROL_H

#include "dvc_motor.h"

void ClawAssemblyControl_Init(Class_Motor_C610 *extend_motor, Class_Motor_C610 *flip_motor);
void ClawAssemblyControl_SyncTargetToNow(void);
void ClawAssemblyControl_Update(uint8_t sbus_connected, uint16_t raw_ch7, float flip_fine_adjust, uint8_t retract_request);
void ClawAssemblyControl_Apply(void);

#endif
