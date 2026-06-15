#include "servo.h"

/* One PWM output: which timer drives it and on which channel. */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
} Servo_t;

/* Timer handles owned by main.c (one timer per servo). */
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim14;
extern TIM_HandleTypeDef htim15;

/* Servo index → timer/channel lookup, populated by Servo_Init. */
static Servo_t servos[SERVO_COUNT];

void Servo_Init(void)
{
    /* Map each logical servo index onto its dedicated timer's channel 1. */
    servos[0].htim = &htim1;  servos[0].channel = TIM_CHANNEL_1;
    servos[1].htim = &htim2;  servos[1].channel = TIM_CHANNEL_1;
    servos[2].htim = &htim3;  servos[2].channel = TIM_CHANNEL_1;
    servos[3].htim = &htim4;  servos[3].channel = TIM_CHANNEL_1;
    servos[4].htim = &htim14; servos[4].channel = TIM_CHANNEL_1;
    servos[5].htim = &htim15; servos[5].channel = TIM_CHANNEL_1;

    for (uint8_t i = 0; i < SERVO_COUNT; i++)
        HAL_TIM_PWM_Start(servos[i].htim, servos[i].channel);
}

void Servo_SetAngle(uint8_t index, float angle)
{
    if (index >= SERVO_COUNT)
        return;
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;

    /* Linear map 0..180° → SERVO_MIN_CCR..SERVO_MAX_CCR, then update compare. */
    uint32_t ccr = (uint32_t)(SERVO_MIN_CCR
                   + (angle / 180.0f) * (SERVO_MAX_CCR - SERVO_MIN_CCR));
    __HAL_TIM_SET_COMPARE(servos[index].htim, servos[index].channel, ccr);
}
