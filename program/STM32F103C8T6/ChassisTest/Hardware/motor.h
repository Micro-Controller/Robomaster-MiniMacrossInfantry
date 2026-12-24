#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f1xx_hal.h"

void Motor_Init(void);
void Motor_Enable(void);
void Motor_Disable(void);
void Motor1_Ctrl(int16_t);
void Motor2_Ctrl(int16_t);
void Motor3_Ctrl(int16_t);
void Motor4_Ctrl(int16_t);

#endif