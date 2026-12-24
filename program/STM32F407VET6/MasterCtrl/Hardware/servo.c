#include "servo.h"

/* CubeMX 生成的定时器句柄 */
extern TIM_HandleTypeDef htim10;

#define SERVO_TIM     (&htim10)
#define SERVO_TIM_CH  TIM_CHANNEL_1

/* 计数频率 1MHz（PSC = 83，TIM4 时钟 84MHz），1 计数 = 1us */
#define SERVO_MIN_PULSE_US  500U    /* 0°  脉宽 */
#define SERVO_MAX_PULSE_US  2500U   /* 180° 脉宽 */
#define SERVO_MIN_ANGLE     0.0f
#define SERVO_MAX_ANGLE     180.0f

void Servo_Init(void)
{
    HAL_TIM_PWM_Start(SERVO_TIM, SERVO_TIM_CH);
    Servo_SetAngle(90.0f);          /* 上电回中位 */
}

void Servo_SetPulse(uint16_t us)
{
    if (us < SERVO_MIN_PULSE_US) us = SERVO_MIN_PULSE_US;
    if (us > SERVO_MAX_PULSE_US) us = SERVO_MAX_PULSE_US;
    __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_TIM_CH, us);
}

void Servo_SetAngle(float angle)
{
    uint16_t pulse;

    if (angle < SERVO_MIN_ANGLE) angle = SERVO_MIN_ANGLE;
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;

    pulse = (uint16_t)(SERVO_MIN_PULSE_US +
            (angle - SERVO_MIN_ANGLE) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)
            / (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE) + 0.5f);

    Servo_SetPulse(pulse);
}