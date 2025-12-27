#ifndef __STEPPER_MOTOR_H__
#define __STEPPER_MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h" 
#include <stdio.h>

void Motor_Direction_Init(void);

void TIM_Config(void);


void Motor_Set_Direction(uint8_t dir);

void Stepper_Motor_Stop(void);

void Stepper_Motor_Start(void);

void Motor_Set_PWM_Duty(int8_t duty_ratio);


#ifdef __cplusplus
}
#endif

#endif
