#include "lift_extend_control.h"

#include "robot_control_params.h"

static Class_Motor_C620 *lift_extend = nullptr;
static float lift_extend_origin = 0.0f;
static float lift_extend_target = 0.0f;
static float lift_extend_stage_target[3] = {0.0f};
static uint8_t lift_extend_home_done = 0U;
static uint8_t lift_extend_command_stage = 0U;
static uint8_t lift_extend_last_switch_stage = 0U;

void LiftExtendControl_Init(Class_Motor_C620 *motor)
{
    lift_extend = motor;
}

void LiftExtendControl_CaptureOrigin(void)
{
    if (lift_extend == nullptr) {
        return;
    }

    lift_extend_origin = lift_extend->Get_Now_Angle();
    lift_extend_target = lift_extend_origin;
    lift_extend_stage_target[0] = lift_extend_origin + RC_LIFT_EXTEND_DIRECTION * RC_LIFT_EXTEND_HOME_TO_FIXED_ANGLE;
    lift_extend_stage_target[1] = lift_extend_stage_target[0] - RC_LIFT_EXTEND_DIRECTION * RC_LIFT_EXTEND_RETRACT_ANGLE;
    lift_extend_stage_target[2] = lift_extend_stage_target[0];
    lift_extend_home_done = 0U;
    lift_extend_command_stage = 0U;
    lift_extend_last_switch_stage = 0U;
    LiftExtendControl_Apply();
}

void LiftExtendControl_SyncTargetToNow(void)
{
    if (lift_extend == nullptr) {
        return;
    }

    lift_extend_target = lift_extend->Get_Now_Angle();
    LiftExtendControl_Apply();
}

void LiftExtendControl_Update(uint8_t sbus_connected, float switch_value, uint16_t init_timer_ticks)
{
    if (lift_extend == nullptr) {
        return;
    }

    uint8_t extend_stage = lift_extend_last_switch_stage;
    if (sbus_connected) {
        extend_stage = (switch_value > 75.0f) ? 1U : 0U;
    }

    if (!lift_extend_home_done) {
        lift_extend_target = lift_extend_stage_target[0];
        if ((fabsf(lift_extend->Get_Now_Angle() - lift_extend_stage_target[0]) < RC_LIFT_EXTEND_DONE_ERROR) &&
            (init_timer_ticks > RC_LIFT_EXTEND_INIT_DELAY_TICKS)) {
            lift_extend_home_done = 1U;
            lift_extend_command_stage = extend_stage;
            if (sbus_connected) {
                lift_extend_last_switch_stage = extend_stage;
            }
        }
    } else {
        if (sbus_connected && (extend_stage != lift_extend_last_switch_stage)) {
            lift_extend_last_switch_stage = extend_stage;
            lift_extend_command_stage = extend_stage;
        }
        lift_extend_target = lift_extend_stage_target[lift_extend_command_stage];
    }
}

void LiftExtendControl_Apply(void)
{
    if (lift_extend == nullptr) {
        return;
    }

    lift_extend->Set_Target_Angle(lift_extend_target);
}
