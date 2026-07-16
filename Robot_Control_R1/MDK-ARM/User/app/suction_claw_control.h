#ifndef SUCTION_CLAW_CONTROL_H
#define SUCTION_CLAW_CONTROL_H

#include "dvc_motor.h"

void SuctionClawControl_Init(Class_Motor_C620 *left_motor, Class_Motor_C620 *right_motor);
void SuctionClawControl_CaptureOrigin(void);
void SuctionClawControl_SyncTargetToNow(void);
void SuctionClawControl_Update(float flip_switch, float fine_adjust);
void SuctionClawControl_UpdateRelay(uint8_t sbus_connected, uint16_t raw_ch6);
void SuctionClawControl_Apply(void);

#endif
