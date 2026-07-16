#ifndef LIFT_CONTROL_H
#define LIFT_CONTROL_H

#include "dvc_motor.h"

void LiftControl_Init(Class_Motor_C620 *left_motor, Class_Motor_C620 *right_motor);
void LiftControl_SyncTargetToNow(void);
void LiftControl_Update(float lift_percent);
void LiftControl_Apply(void);

#endif
