#ifndef LIFT_EXTEND_CONTROL_H
#define LIFT_EXTEND_CONTROL_H

#include "dvc_motor.h"

void LiftExtendControl_Init(Class_Motor_C620 *motor);
void LiftExtendControl_CaptureOrigin(void);
void LiftExtendControl_SyncTargetToNow(void);
void LiftExtendControl_Update(uint8_t sbus_connected, float switch_value, uint16_t init_timer_ticks);
void LiftExtendControl_Apply(void);

#endif
