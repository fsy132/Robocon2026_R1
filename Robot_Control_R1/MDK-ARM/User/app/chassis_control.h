#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "dvc_motor.h"

void ChassisControl_Init(Class_Motor_C620 *left_front,
                         Class_Motor_C620 *left_rear,
                         Class_Motor_C620 *right_rear,
                         Class_Motor_C620 *right_front);

void ChassisControl_SyncTargetToNow(void);
void ChassisControl_Move(float vx, float vy, float w);

#endif
