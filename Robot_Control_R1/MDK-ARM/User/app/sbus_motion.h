#ifndef SBUS_MOTION_H
#define SBUS_MOTION_H

#include "dvc_motor.h"

typedef struct {
    Class_Motor_C620 *arm_m3508;
    Class_Motor_C620 *arm_m2006_1;
    Class_Motor_C620 *arm_m2006_2;
    volatile float *robot_yaw;
} SbusMotionContext_t;

void SbusMotion_Init(const SbusMotionContext_t *context);
void SbusMotion_Execute(void);

#endif
