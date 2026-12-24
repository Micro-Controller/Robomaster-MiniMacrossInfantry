#include <stdbool.h>
#include "tim.h"
#define PWM_ARR  1440          /* 50kHz @72MHz */
#define PWM_DUTY(ch, pct)  __HAL_TIM_SET_COMPARE(&htim3, (ch), (PWM_ARR * (pct) / 100))

//初始化

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

void Motor_Enable(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
}

void Motor_Disable(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
}

//单电机控制

void Motor4_Ctrl(int16_t torque){
    if (torque < -100) torque = -100;
    if (torque > 100) torque = 100;
    if(torque < 0)
    {
        torque = -torque;
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    }else{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    }
    PWM_DUTY(TIM_CHANNEL_1, torque);
}

void Motor3_Ctrl(int16_t torque){
    if (torque < -100) torque = -100;
    if (torque > 100) torque = 100;
    if(torque < 0)
    {
        torque = -torque;
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
    }else{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
    }
    PWM_DUTY(TIM_CHANNEL_2, torque);
}

void Motor1_Ctrl(int16_t torque){
    if (torque < -100) torque = -100;
    if (torque > 100) torque = 100;
    if(torque < 0)
    {
        torque = -torque;
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
    }else{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    PWM_DUTY(TIM_CHANNEL_3, torque);
}

void Motor2_Ctrl(int16_t torque){
    if (torque < -100) torque = -100;
    if (torque > 100) torque = 100;
    if(torque < 0)
    {
        torque = -torque;
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    }else{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    }
    PWM_DUTY(TIM_CHANNEL_4, torque);
}

