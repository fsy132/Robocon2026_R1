#include "sbus_motion.h"

#include "chassis_control.h"
#include "claw_assembly_control.h"
#include "lift_control.h"
#include "lift_extend_control.h"
#include "robot_control_params.h"
#include "sbus.h"
#include "sbus_control.h"
#include "suction_claw_control.h"

static SbusMotionContext_t motion_context = {0};
static uint8_t context_ready = 0U;
static uint16_t arm_init_timer = 0U;
static uint8_t arm_init_flag = 0U;
static float arm_target[3] = {0.0f};
static float target_yaw = 0.0f;

static uint8_t get_ch8_retract_request(void)
{
    uint8_t ch8_active = 0U;

    if (SBUS_CH.ConnectState && SBUS_CH.CH8 > RC_CH8_RETRACT_THRESHOLD) {
        ch8_active = 1U;
    }

    return ch8_active;
}

static float read_robot_yaw(void)
{
    if (motion_context.robot_yaw == nullptr) {
        return 0.0f;
    }
    return *motion_context.robot_yaw;
}

static void backup_arm_sync_target_to_now(void)
{
    if (motion_context.arm_m3508 != nullptr) arm_target[0] = motion_context.arm_m3508->Get_Now_Angle();
    if (motion_context.arm_m2006_1 != nullptr) arm_target[1] = motion_context.arm_m2006_1->Get_Now_Angle();
    if (motion_context.arm_m2006_2 != nullptr) arm_target[2] = motion_context.arm_m2006_2->Get_Now_Angle();
}

static void backup_arm_apply_targets(void)
{
    if (motion_context.arm_m3508 != nullptr) motion_context.arm_m3508->Set_Target_Angle(arm_target[0]);
    if (motion_context.arm_m2006_1 != nullptr) motion_context.arm_m2006_1->Set_Target_Angle(arm_target[1]);
    if (motion_context.arm_m2006_2 != nullptr) motion_context.arm_m2006_2->Set_Target_Angle(arm_target[2]);
}

static void apply_all_targets(void)
{
    backup_arm_apply_targets();
    LiftControl_Apply();
    LiftExtendControl_Apply();
    SuctionClawControl_Apply();
    ClawAssemblyControl_Apply();
}

static void capture_initial_targets(float current_yaw)
{
    backup_arm_sync_target_to_now();
    LiftControl_SyncTargetToNow();
    LiftExtendControl_CaptureOrigin();
    SuctionClawControl_CaptureOrigin();
    ClawAssemblyControl_SyncTargetToNow();
    ChassisControl_SyncTargetToNow();
    target_yaw = current_yaw;
}

static void update_backup_arm_targets(void)
{
    arm_target[0] += (G_SbusValue.Arm_Axis3 / 100.0f) * RC_BACKUP_M3508_SPEED * 0.001f;
    if (arm_target[0] > RC_BACKUP_M3508_MAX_ANGLE) arm_target[0] = RC_BACKUP_M3508_MAX_ANGLE;
    if (arm_target[0] < -RC_BACKUP_M3508_MAX_ANGLE) arm_target[0] = -RC_BACKUP_M3508_MAX_ANGLE;

    float m2006_omega_cmd = (G_SbusValue.Arm_Axis4 / 100.0f) * RC_BACKUP_M2006_SPEED * 0.001f;
    arm_target[1] += m2006_omega_cmd;
    if (arm_target[1] > RC_BACKUP_M2006_MAX_ANGLE) arm_target[1] = RC_BACKUP_M2006_MAX_ANGLE;
    if (arm_target[1] < -RC_BACKUP_M2006_MAX_ANGLE) arm_target[1] = -RC_BACKUP_M2006_MAX_ANGLE;

    arm_target[2] -= m2006_omega_cmd;
    if (arm_target[2] > RC_BACKUP_M2006_MAX_ANGLE) arm_target[2] = RC_BACKUP_M2006_MAX_ANGLE;
    if (arm_target[2] < -RC_BACKUP_M2006_MAX_ANGLE) arm_target[2] = -RC_BACKUP_M2006_MAX_ANGLE;
}

void SbusMotion_Init(const SbusMotionContext_t *context)
{
    if (context == nullptr) {
        context_ready = 0U;
        return;
    }

    motion_context = *context;
    context_ready = 1U;
    arm_init_timer = 0U;
    arm_init_flag = 0U;
}

void SbusMotion_Execute(void)
{
    if (!context_ready) {
        return;
    }

    uint8_t ch8_active = get_ch8_retract_request();
    SuctionClawControl_UpdateRelay(SBUS_CH.ConnectState, SBUS_CH.CH6);

    float target_vx_raw = -(G_SbusValue.Vx / 100.0f) * RC_MAX_WHEEL_SPEED;
    float target_vy_raw = (G_SbusValue.Vy / 100.0f) * RC_MAX_WHEEL_SPEED;
    float target_w_raw = (G_SbusValue.W / 100.0f) * RC_MAX_WHEEL_SPEED;
    const float current_yaw = read_robot_yaw();

    if (arm_init_flag == 0U) {
        if (arm_init_timer == 0U) {
            capture_initial_targets(current_yaw);
        }

        arm_init_timer++;
        if (arm_init_timer >= 1000U) {
            arm_init_flag = 1U;
        }
    }

    ClawAssemblyControl_Update(SBUS_CH.ConnectState, G_SbusValue.Raw_CH7, G_SbusValue.Arm_Axis6, ch8_active);

    if (SBUS_CH.ConnectState) {
        float suction_flip_switch = (G_SbusValue.Aux2 >= -50.0f) ? G_SbusValue.Arm_Axis4 : 0.0f;
        SuctionClawControl_Update(suction_flip_switch, G_SbusValue.Arm_Axis5);
    }

    if (G_SbusValue.Aux2 >= -50.0f) {
        LiftControl_Update(G_SbusValue.LiftPercent);
        LiftExtendControl_Update(SBUS_CH.ConnectState, G_SbusValue.Arm_Axis3, arm_init_timer);

        if (G_SbusValue.RobotMode == 0) {
            float final_w = target_w_raw;
            const float w_deadzone = 3.0f;

            if (fabsf(final_w) < w_deadzone) {
                final_w = 0.0f;
            }
            target_yaw = current_yaw;

            ChassisControl_Move(target_vx_raw, target_vy_raw, final_w);
            apply_all_targets();
        } else {
            ChassisControl_Move(0.0f, 0.0f, 0.0f);
            target_yaw = current_yaw;

            if (arm_init_flag == 1U) {
                update_backup_arm_targets();
            }
            apply_all_targets();
        }
    } else {
        ChassisControl_Move(0.0f, 0.0f, 0.0f);
        target_yaw = current_yaw;

        backup_arm_sync_target_to_now();
        LiftControl_SyncTargetToNow();
        LiftExtendControl_SyncTargetToNow();
        if (!SBUS_CH.ConnectState) {
            SuctionClawControl_SyncTargetToNow();
        }
        ClawAssemblyControl_SyncTargetToNow();
        apply_all_targets();
    }
}
