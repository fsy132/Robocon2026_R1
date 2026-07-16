#include "chassis_control.h"

#include "robot_control_params.h"

static Class_Motor_C620 *motor_lf = nullptr;
static Class_Motor_C620 *motor_lr = nullptr;
static Class_Motor_C620 *motor_rr = nullptr;
static Class_Motor_C620 *motor_rf = nullptr;

static float chassis_target_angle[4] = {0.0f};
static float vx_f = 0.0f;
static float vy_f = 0.0f;
static float w_f = 0.0f;

void ChassisControl_Init(Class_Motor_C620 *left_front,
                         Class_Motor_C620 *left_rear,
                         Class_Motor_C620 *right_rear,
                         Class_Motor_C620 *right_front)
{
    motor_lf = left_front;
    motor_lr = left_rear;
    motor_rr = right_rear;
    motor_rf = right_front;
}

void ChassisControl_SyncTargetToNow(void)
{
    if (motor_lf == nullptr || motor_lr == nullptr || motor_rr == nullptr || motor_rf == nullptr) {
        return;
    }

    vx_f = 0.0f;
    vy_f = 0.0f;
    w_f = 0.0f;

    chassis_target_angle[0] = motor_lf->Get_Now_Angle();
    chassis_target_angle[1] = motor_lr->Get_Now_Angle();
    chassis_target_angle[2] = motor_rr->Get_Now_Angle();
    chassis_target_angle[3] = motor_rf->Get_Now_Angle();

    motor_lf->Set_Target_Angle(chassis_target_angle[0]);
    motor_lr->Set_Target_Angle(chassis_target_angle[1]);
    motor_rr->Set_Target_Angle(chassis_target_angle[2]);
    motor_rf->Set_Target_Angle(chassis_target_angle[3]);
}

void ChassisControl_Move(float vx, float vy, float w)
{
    if (motor_lf == nullptr || motor_lr == nullptr || motor_rr == nullptr || motor_rf == nullptr) {
        return;
    }

    if ((fabsf(vx) < RC_CHASSIS_STOP_DEADZONE) &&
        (fabsf(vy) < RC_CHASSIS_STOP_DEADZONE) &&
        (fabsf(w) < RC_CHASSIS_STOP_DEADZONE)) {
        vx_f = 0.0f;
        vy_f = 0.0f;
        w_f = 0.0f;
        motor_lf->Set_Target_Angle(chassis_target_angle[0]);
        motor_lr->Set_Target_Angle(chassis_target_angle[1]);
        motor_rr->Set_Target_Angle(chassis_target_angle[2]);
        motor_rf->Set_Target_Angle(chassis_target_angle[3]);
        return;
    }

    vx_f = (fabsf(vx) < RC_CHASSIS_STOP_DEADZONE) ? 0.0f : (RC_CHASSIS_FILTER_ALPHA * vx + (1.0f - RC_CHASSIS_FILTER_ALPHA) * vx_f);
    vy_f = (fabsf(vy) < RC_CHASSIS_STOP_DEADZONE) ? 0.0f : (RC_CHASSIS_FILTER_ALPHA * vy + (1.0f - RC_CHASSIS_FILTER_ALPHA) * vy_f);
    w_f  = (fabsf(w)  < RC_CHASSIS_STOP_DEADZONE) ? 0.0f : (RC_CHASSIS_FILTER_ALPHA * w  + (1.0f - RC_CHASSIS_FILTER_ALPHA) * w_f);

    float target_fl = -vx_f + vy_f + w_f * RC_CHASSIS_K;
    float target_fr =  vx_f + vy_f + w_f * RC_CHASSIS_K;
    float target_rl = -vx_f - vy_f + w_f * RC_CHASSIS_K;
    float target_rr =  vx_f - vy_f + w_f * RC_CHASSIS_K;

    float max_wheel_speed = fmaxf(fmaxf(fabsf(target_fl), fabsf(target_fr)),
                                  fmaxf(fabsf(target_rl), fabsf(target_rr)));
    if (max_wheel_speed > RC_MAX_WHEEL_SPEED) {
        target_fl = (target_fl / max_wheel_speed) * RC_MAX_WHEEL_SPEED;
        target_fr = (target_fr / max_wheel_speed) * RC_MAX_WHEEL_SPEED;
        target_rl = (target_rl / max_wheel_speed) * RC_MAX_WHEEL_SPEED;
        target_rr = (target_rr / max_wheel_speed) * RC_MAX_WHEEL_SPEED;
    }

    chassis_target_angle[0] += target_fl * RC_CHASSIS_CONTROL_DT;
    chassis_target_angle[3] += target_fr * RC_CHASSIS_CONTROL_DT;
    chassis_target_angle[1] += target_rl * RC_CHASSIS_CONTROL_DT;
    chassis_target_angle[2] += target_rr * RC_CHASSIS_CONTROL_DT;

    motor_lf->Set_Target_Angle(chassis_target_angle[0]);
    motor_rf->Set_Target_Angle(chassis_target_angle[3]);
    motor_lr->Set_Target_Angle(chassis_target_angle[1]);
    motor_rr->Set_Target_Angle(chassis_target_angle[2]);
}
