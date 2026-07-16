#include "claw_assembly_control.h"

#include "gpio.h"
#include "robot_control_params.h"

enum {
    CLAW_STAGE_OPEN = 0,
    CLAW_STAGE_CLAMPED = 1,
    CLAW_STAGE_STOWED = 2
};

enum {
    CLAW_SEQ_START_EXTEND = 0,
    CLAW_SEQ_IDLE,
    CLAW_SEQ_TO_HIGH_FLIP,
    CLAW_SEQ_TO_HIGH_WAIT,
    CLAW_SEQ_TO_MID_EXTEND,
    CLAW_SEQ_TO_MID_UNFLIP
};

static Class_Motor_C610 *claw_extend = nullptr;
static Class_Motor_C610 *claw_flip = nullptr;

static uint8_t init_flag = 0U;
static uint8_t current_stage = CLAW_STAGE_OPEN;
static uint8_t seq_state = CLAW_SEQ_START_EXTEND;
static uint8_t last_target_stage = CLAW_STAGE_OPEN;
static float extend_retracted_target = 0.0f;
static float extend_extended_target = 0.0f;
static float extend_auto_retracted_target = 0.0f;
static float flip_origin_target = 0.0f;
static float flip_flipped_target = 0.0f;
static float claw_target[2] = {0.0f};
static uint32_t seq_enter_tick = 0U;
static uint32_t high_flip_done_tick = 0U;

static uint8_t get_ch7_stage(uint16_t ch7_value)
{
    if (ch7_value < RC_CH7_LOW_THRESHOLD) return CLAW_STAGE_OPEN;
    if (ch7_value < RC_CH7_HIGH_THRESHOLD) return CLAW_STAGE_CLAMPED;
    return CLAW_STAGE_STOWED;
}

void ClawAssemblyControl_Init(Class_Motor_C610 *extend_motor, Class_Motor_C610 *flip_motor)
{
    claw_extend = extend_motor;
    claw_flip = flip_motor;
}

void ClawAssemblyControl_SyncTargetToNow(void)
{
    if (claw_extend == nullptr || claw_flip == nullptr) {
        return;
    }

    claw_target[0] = claw_extend->Get_Now_Angle();
    claw_target[1] = claw_flip->Get_Now_Angle();
    ClawAssemblyControl_Apply();
}

static float get_flip_fine_offset(float fine_adjust)
{
    float offset = RC_CLAW_FLIP_FINE_DIRECTION * (fine_adjust / 100.0f) * RC_CLAW_FLIP_FINE_LIMIT;
    if (offset > RC_CLAW_FLIP_FINE_LIMIT) offset = RC_CLAW_FLIP_FINE_LIMIT;
    if (offset < -RC_CLAW_FLIP_FINE_LIMIT) offset = -RC_CLAW_FLIP_FINE_LIMIT;
    return offset;
}

void ClawAssemblyControl_Update(uint8_t sbus_connected, uint16_t raw_ch7, float flip_fine_adjust, uint8_t retract_request)
{
    if (claw_extend == nullptr || claw_flip == nullptr) {
        return;
    }

    if (!sbus_connected) {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
        return;
    }

    uint8_t target_stage = get_ch7_stage(raw_ch7);
    uint32_t now_tick = HAL_GetTick();
    GPIO_PinState pd13_state = GPIO_PIN_RESET;

    if (!init_flag) {
        extend_retracted_target = claw_extend->Get_Now_Angle();
        extend_extended_target = extend_retracted_target + RC_CLAW_EXTEND_DIRECTION * RC_CLAW_EXTEND_ANGLE;
        extend_auto_retracted_target = extend_extended_target +
                                       (extend_retracted_target - extend_extended_target) *
                                       RC_CLAW_EXTEND_AUTO_RETRACT_RATIO;
        flip_origin_target = claw_flip->Get_Now_Angle();
        flip_flipped_target = flip_origin_target + RC_CLAW_FLIP_DIRECTION * RC_CLAW_FLIP_ANGLE;
        claw_target[0] = extend_extended_target;
        claw_target[1] = flip_origin_target;
        current_stage = CLAW_STAGE_OPEN;
        seq_state = CLAW_SEQ_START_EXTEND;
        last_target_stage = target_stage;
        seq_enter_tick = now_tick;
        init_flag = 1U;
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
    }

    float flip_fine_offset = get_flip_fine_offset(flip_fine_adjust);
    float flip_origin_target_adjusted = flip_origin_target + flip_fine_offset;
    float flip_flipped_target_adjusted = flip_flipped_target + flip_fine_offset;

    if ((target_stage == CLAW_STAGE_STOWED) &&
        (seq_state != CLAW_SEQ_TO_HIGH_FLIP) &&
        (seq_state != CLAW_SEQ_TO_HIGH_WAIT) &&
        ((current_stage != CLAW_STAGE_STOWED) ||
         (fabsf(claw_flip->Get_Now_Angle() - flip_flipped_target_adjusted) >= RC_CLAW_ANGLE_DONE_ERROR))) {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
        current_stage = CLAW_STAGE_CLAMPED;
        seq_state = CLAW_SEQ_TO_HIGH_FLIP;
        seq_enter_tick = now_tick;
    }

    if (target_stage != last_target_stage) {
        last_target_stage = target_stage;
        if (target_stage != CLAW_STAGE_STOWED) {
            if (current_stage == CLAW_STAGE_STOWED) {
                seq_state = CLAW_SEQ_TO_MID_EXTEND;
                seq_enter_tick = now_tick;
            } else if ((seq_state == CLAW_SEQ_TO_HIGH_FLIP) ||
                       (seq_state == CLAW_SEQ_TO_HIGH_WAIT)) {
                seq_state = CLAW_SEQ_TO_MID_UNFLIP;
                seq_enter_tick = now_tick;
            }
        }
    }

    switch (seq_state) {
    case CLAW_SEQ_START_EXTEND:
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14,
                          (target_stage >= CLAW_STAGE_CLAMPED) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        claw_target[0] = extend_extended_target;
        claw_target[1] = flip_origin_target_adjusted;
        if ((fabsf(claw_extend->Get_Now_Angle() - extend_extended_target) < RC_CLAW_ANGLE_DONE_ERROR) ||
            ((now_tick - seq_enter_tick) >= RC_CLAW_EXTEND_TIMEOUT_MS)) {
            current_stage = (target_stage >= CLAW_STAGE_CLAMPED) ? CLAW_STAGE_CLAMPED : CLAW_STAGE_OPEN;
            if (target_stage == CLAW_STAGE_STOWED) {
                seq_state = CLAW_SEQ_TO_HIGH_FLIP;
            } else {
                seq_state = CLAW_SEQ_IDLE;
            }
            seq_enter_tick = now_tick;
        }
        break;

    case CLAW_SEQ_IDLE:
        if (current_stage == CLAW_STAGE_OPEN) {
            claw_target[0] = extend_extended_target;
            claw_target[1] = flip_origin_target_adjusted;
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14,
                              (target_stage >= CLAW_STAGE_CLAMPED) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            if (target_stage >= CLAW_STAGE_CLAMPED) {
                current_stage = CLAW_STAGE_CLAMPED;
                if (target_stage == CLAW_STAGE_STOWED) {
                    seq_state = CLAW_SEQ_TO_HIGH_FLIP;
                    seq_enter_tick = now_tick;
                }
            }
        } else if (current_stage == CLAW_STAGE_CLAMPED) {
            claw_target[0] = extend_extended_target;
            claw_target[1] = flip_origin_target_adjusted;
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14,
                              (target_stage == CLAW_STAGE_OPEN) ? GPIO_PIN_RESET : GPIO_PIN_SET);
            if (target_stage == CLAW_STAGE_OPEN) {
                current_stage = CLAW_STAGE_OPEN;
            } else if (target_stage == CLAW_STAGE_STOWED) {
                seq_state = CLAW_SEQ_TO_HIGH_FLIP;
                seq_enter_tick = now_tick;
            }
        } else {
            claw_target[0] = (retract_request != 0U) ? extend_retracted_target : extend_auto_retracted_target;
            claw_target[1] = flip_flipped_target_adjusted;
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
            if (target_stage == CLAW_STAGE_STOWED) {
                pd13_state = GPIO_PIN_SET;
            }
            if (target_stage != CLAW_STAGE_STOWED) {
                seq_state = CLAW_SEQ_TO_MID_EXTEND;
                seq_enter_tick = now_tick;
            } else if (fabsf(claw_flip->Get_Now_Angle() - flip_flipped_target_adjusted) >= RC_CLAW_ANGLE_DONE_ERROR) {
                current_stage = CLAW_STAGE_CLAMPED;
                seq_state = CLAW_SEQ_TO_HIGH_FLIP;
                seq_enter_tick = now_tick;
            }
        }
        break;

    case CLAW_SEQ_TO_HIGH_FLIP:
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
        claw_target[0] = extend_extended_target;
        claw_target[1] = flip_flipped_target_adjusted;
        if ((fabsf(claw_flip->Get_Now_Angle() - flip_flipped_target_adjusted) < RC_CLAW_ANGLE_DONE_ERROR) ||
            ((now_tick - seq_enter_tick) >= RC_CLAW_FLIP_TIMEOUT_MS)) {
            high_flip_done_tick = now_tick;
            seq_state = CLAW_SEQ_TO_HIGH_WAIT;
            seq_enter_tick = now_tick;
        }
        break;

    case CLAW_SEQ_TO_HIGH_WAIT:
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
        claw_target[0] = extend_extended_target;
        claw_target[1] = flip_flipped_target_adjusted;
        if ((HAL_GetTick() - high_flip_done_tick) >= RC_CLAW_HIGH_FLIP_WAIT_MS) {
            pd13_state = GPIO_PIN_SET;
            claw_target[0] = (retract_request != 0U) ? extend_retracted_target : extend_auto_retracted_target;
            current_stage = CLAW_STAGE_STOWED;
            seq_state = CLAW_SEQ_IDLE;
            seq_enter_tick = now_tick;
        }
        break;

    case CLAW_SEQ_TO_MID_EXTEND:
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
        claw_target[0] = extend_extended_target;
        claw_target[1] = flip_flipped_target_adjusted;
        if ((fabsf(claw_extend->Get_Now_Angle() - extend_extended_target) < RC_CLAW_ANGLE_DONE_ERROR) ||
            ((now_tick - seq_enter_tick) >= RC_CLAW_EXTEND_TIMEOUT_MS)) {
            seq_state = CLAW_SEQ_TO_MID_UNFLIP;
            seq_enter_tick = now_tick;
        }
        break;

    case CLAW_SEQ_TO_MID_UNFLIP:
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
        claw_target[0] = extend_extended_target;
        claw_target[1] = flip_origin_target_adjusted;
        if ((fabsf(claw_flip->Get_Now_Angle() - flip_origin_target_adjusted) < RC_CLAW_ANGLE_DONE_ERROR) ||
            ((now_tick - seq_enter_tick) >= RC_CLAW_FLIP_TIMEOUT_MS)) {
            current_stage = CLAW_STAGE_CLAMPED;
            seq_state = CLAW_SEQ_IDLE;
            seq_enter_tick = now_tick;
        }
        break;

    default:
        seq_state = CLAW_SEQ_IDLE;
        seq_enter_tick = now_tick;
        break;
    }

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, pd13_state);
}

void ClawAssemblyControl_Apply(void)
{
    if (claw_extend == nullptr || claw_flip == nullptr) {
        return;
    }

    claw_extend->Set_Target_Angle(claw_target[0]);
    claw_flip->Set_Target_Angle(claw_target[1]);
}
