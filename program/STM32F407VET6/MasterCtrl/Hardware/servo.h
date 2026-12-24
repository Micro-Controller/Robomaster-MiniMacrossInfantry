#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

/* 舵机驱动：STM32F407VET6 + PB8(TIM10_CH1) */
void Servo_Init(void);              /* 启动 PWM，回到 90° 中位 */
void Servo_SetPulse(uint16_t us);  /* 直接给脉宽，单位 us，限幅 500~2500 */
void Servo_SetAngle(float angle);  /* 给角度，单位 度，限幅 0~180 */

#endif
