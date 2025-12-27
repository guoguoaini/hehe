#ifndef _TIMER_H
#define _TIMER_H
#include "sys.h"
#include "io.h" 

void TIM4_Int_Init(u16 arr,u16 psc);	//定时器4定义，用于中断发送
void TIM7_Int_Init(u16 arr,u16 psc);
void TIM12_Int_Init(u16 arr,u16 psc);

void TIM2_CH2_PWM_Init(u16 arr,u16 psc);	//定时器2PWM输出,PAN
void TIM3_CH2_PWM_Init(u16 arr,u16 psc);	//定时器3PWM输出,TITL
void TIM5_CH1_PWM_Init(u16 arr,u16 psc);	//定时器5PWM输出,TITL
void TIM9_CH2_PWM_Init(u16 arr,u16 psc);	//定时器9PWM输出,DOLLY
void TIM10_CH1_PWM_Init(u16 arr,u16 psc);	//定时器10PWM输出,DOLLY
void TIM4_CH1_PWM_Init(u16 arr,u16 psc);	//定时器4PWM输出,FOLLOW_FOCUS
void SetPWM(u32 arr);		//设置重装载值,DOLLY
void SetPWM2(u32 arr);	//设置重装载值,PAN
void SetPWM3(u32 arr);	//设置重装载值,TITL
void SetPWM5(u32 arr);	//设置重装载值,TOWER
void SetPWM4(u32 arr);	//设置重装载值,FOLLOW_FOCUS
u16 Check_J_MAX(u32 C_S_remain,u16 C_J_NOW);
u16 Check_J_MAX2(u32 C_S_remain);
void LOW_start(void);
void Restart_System(void);
void MAX_reset(void);

void timer_handle(void);
void timer_event_handle(void);
typedef struct timer
{
	unsigned int _10ms;
	unsigned int _40ms;
	unsigned int _50ms;
	unsigned int _100ms;
	unsigned int _200ms;
	unsigned int _500ms;
} Timer_Type_t;
extern Timer_Type_t timer;

typedef struct tim7
{
	unsigned char camera_stabilizer_follow_focus_control;
	unsigned short int command_times;
	unsigned short int tim7_time;
	
	unsigned char camera_stabilizer_follow_focus_sys_control;
	unsigned char command_sys_times;
	unsigned short int tim7_sys_time;
} Timer7_Type_t;
extern Timer7_Type_t timer7;

int get_step_size(int speed);
#endif










