#include "suction_claw_control.h"

#include "gpio.h"
#include "robot_control_params.h"

static Class_Motor_C620 *suction_left = nullptr;
static Class_Motor_C620 *suction_right = nullptr;
static float suction_origin[2] = {0.0f};
static float suction_target[2] = {0.0f};
static float suction_fine_offset = 0.0f;

void SuctionClawControl_Init(Class_Motor_C620 *left_motor, Class_Motor_C620 *right_motor)
{
    suction_left = left_motor;
    suction_right = right_motor;
}

void SuctionClawControl_CaptureOrigin(void)
{
    if (suction_left == nullptr || suction_right == nullptr) {
        return;
    }

    suction_target[0] = suction_left->Get_Now_Angle();
    suction_target[1] = suction_right->Get_Now_Angle();
    suction_origin[0] = suction_target[0];
    suction_origin[1] = suction_target[1];
    suction_fine_offset = 0.0f;
    SuctionClawControl_Apply();
}

void SuctionClawControl_SyncTargetToNow(void)
{
    if (suction_left == nullptr || suction_right == nullptr) {
        return;
    }

    suction_target[0] = suction_left->Get_Now_Angle();
    suction_target[1] = suction_right->Get_Now_Angle();
    SuctionClawControl_Apply();
}

void SuctionClawControl_Update(float flip_switch, float fine_adjust)
{
    suction_fine_offset = RC_SUCTION_CLAW_FINE_DIRECTION * (fine_adjust / 100.0f) * RC_SUCTION_CLAW_FINE_LIMIT;
    if (suction_fine_offset > RC_SUCTION_CLAW_FINE_LIMIT) suction_fine_offset = RC_SUCTION_CLAW_FINE_LIMIT;
    if (suction_fine_offset < -RC_SUCTION_CLAW_FINE_LIMIT) suction_fine_offset = -RC_SUCTION_CLAW_FINE_LIMIT;

    float flip_offset = suction_fine_offset;
    if (flip_switch > 50.0f) {
        flip_offset += RC_SUCTION_CLAW_FLIP_ANGLE;
    }

    suction_target[0] = suction_origin[0] + flip_offset;
    suction_target[1] = suction_origin[1] - flip_offset;
}

void SuctionClawControl_UpdateRelay(uint8_t sbus_connected, uint16_t raw_ch6)
{
    GPIO_PinState suction_state = GPIO_PIN_RESET;
    GPIO_PinState claw_state = GPIO_PIN_RESET;

    if (sbus_connected) {
        if (raw_ch6 <= RC_CH6_HIGH_POSITION_MAX_RAW) {
            suction_state = GPIO_PIN_SET;
            claw_state = GPIO_PIN_SET;
        } else if (raw_ch6 < RC_CH6_DEFAULT_POSITION_MIN_RAW) {
            suction_state = GPIO_PIN_SET;
            claw_state = GPIO_PIN_RESET;
        }
    }

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, suction_state);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, claw_state);
}

void SuctionClawControl_Apply(void)
{
    if (suction_left == nullptr || suction_right == nullptr) {
        return;
    }

    suction_left->Set_Target_Angle(suction_target[0]);
    suction_right->Set_Target_Angle(suction_target[1]);
}
