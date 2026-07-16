#include "lift_control.h"

#include "robot_control_params.h"

static Class_Motor_C620 *lift_left = nullptr;
static Class_Motor_C620 *lift_right = nullptr;
static float lift_target_rad = 0.0f;

void LiftControl_Init(Class_Motor_C620 *left_motor, Class_Motor_C620 *right_motor)
{
    lift_left = left_motor;
    lift_right = right_motor;
}

void LiftControl_SyncTargetToNow(void)
{
    if (lift_left == nullptr || lift_right == nullptr) {
        return;
    }

    lift_target_rad = 0.5f * (-lift_left->Get_Now_Angle() + lift_right->Get_Now_Angle());
    LiftControl_Apply();
}

void LiftControl_Update(float lift_percent)
{
    lift_target_rad -= (lift_percent / 100.0f) * RC_LIFT_MANUAL_SPEED * RC_CHASSIS_CONTROL_DT;
    if (lift_target_rad > RC_LIFT_MAX_ANGLE) lift_target_rad = RC_LIFT_MAX_ANGLE;
    if (lift_target_rad < -RC_LIFT_MAX_ANGLE) lift_target_rad = -RC_LIFT_MAX_ANGLE;
}

void LiftControl_Apply(void)
{
    if (lift_left == nullptr || lift_right == nullptr) {
        return;
    }

    lift_left->Set_Target_Angle(-lift_target_rad);
    lift_right->Set_Target_Angle(lift_target_rad);
}
