#include "timer.h"
#include "io.h" 
#include "usart.h"
#include "delay.h"
#include "math.h"
#include "control.h"
#include "lora.h"
#include "dji_sdk.h"
#include "addr_entry_device.h"
#include "followfocus.h"
#include "stepper_motor_follow_focus.h"
#include "servo_motor.h"


u16 i_RX, i_WIFI;
u8 RX_on_flage = 0;
u8 RX_sec_time_on_flage = 0;
//u8 chuange_motor_speed_flag=0;

u32 cs_time[5];

u32 UE155_time, UE155_time2;
u16 check_lora_switch_delay = 0;

Timer7_Type_t timer7;
Timer_Type_t timer; //定义定时器标志变量

extern u8 foucus_moto_time_start_flag;
extern u8 send_data_time_cnt;
extern u8  motor_speed_now;
extern u8 dog_flag;
extern u8 lora_senddata_daley;
extern u8 set_point_done;
u8 dog_dog=0;
u8 dog_dog2=0;

//通用定时器中断初始化
// arr：自动重装值。
// psc：时钟预分频数
//定时器溢出时间计算方法:Tout=((arr+1)*(psc+1))/Ft us.
// Ft=定时器工作频率,单位:Mhz
//定时器4
void TIM4_Int_Init(u16 arr, u16 psc)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE); ///使能TIM3时钟

	TIM_TimeBaseInitStructure.TIM_Period = arr;						//自动重装载值
	TIM_TimeBaseInitStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; //向上计数模式
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure); //初始化TIM4

	TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE); //允许定时器4更新中断
	TIM_Cmd(TIM4, DISABLE);					   //失能定时器4

	NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;													 //定时器4中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER4_NVIC_IRQChannelPreemptionPriority; //抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER4_NVIC_IRQChannelSubPriority;				 //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
	memset(&timer, 0, sizeof(timer));
}

//定时器7
void TIM7_Int_Init(u16 arr, u16 psc)		
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE); ///使能TIM3时钟

	TIM_TimeBaseInitStructure.TIM_Period = arr;						//自动重装载值
	TIM_TimeBaseInitStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; //向上计数模式
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

	TIM_TimeBaseInit(TIM7, &TIM_TimeBaseInitStructure); //初始化TIM4

	TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE); //允许定时器4更新中断
	TIM_Cmd(TIM7, DISABLE);					   //失能定时器4

	NVIC_InitStructure.NVIC_IRQChannel = TIM7_IRQn;													 //定时器4中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER7_NVIC_IRQChannelPreemptionPriority; //抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER7_NVIC_IRQChannelSubPriority;				 //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
	memset(&timer7, 0, sizeof(timer7));
}

//通用定时器中断初始化
// arr：自动重装值。
// psc：时钟预分频数
//定时器溢出时间计算方法:Tout=((arr+1)*(psc+1))/Ft us.
// Ft=定时器工作频率,单位:Mhz
//定时器12
void TIM12_Int_Init(u16 arr, u16 psc)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM12, ENABLE); ///使能TIM3时钟

	TIM_TimeBaseInitStructure.TIM_Period = arr;						//自动重装载值
	TIM_TimeBaseInitStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; //向上计数模式
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

	TIM_TimeBaseInit(TIM12, &TIM_TimeBaseInitStructure); //初始化

	TIM_ITConfig(TIM12, TIM_IT_Update, ENABLE); //允许定时器4更新中断
	TIM_Cmd(TIM12, DISABLE);					//失能定时器

	NVIC_InitStructure.NVIC_IRQChannel = TIM8_BRK_TIM12_IRQn;										  //定时器中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER12_NVIC_IRQChannelPreemptionPriority; //抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER12_NVIC_IRQChannelSubPriority;				  //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
	memset(&timer, 0, sizeof(timer));
}

//定时器9定义PWM输出和开启中断 DOLLY
void TIM9_CH2_PWM_Init(u16 arr, u16 psc) // TIM9
{
	GPIO_InitTypeDef GPIO_InitStructure; //
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM9, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;	 // GPIOA3
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; //
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推完复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;   //上拉与否无所谓
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_TIM9);

	TIM_TimeBaseStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //
	TIM_TimeBaseStructure.TIM_Period = arr;						//??????
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM9, &TIM_TimeBaseStructure); //??????9

	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;			  // PWM1为正常占空比模式
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //互补输出允许
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;	  // HIGH为占空比高级性，此时占空比为29%，LOW则为反极性，占空比为80%
	TIM_OCInitStructure.TIM_Pulse = 0;							  //占空比数值

	TIM_OC2Init(TIM9, &TIM_OCInitStructure);

	TIM_OC2PreloadConfig(TIM9, TIM_OCPreload_Enable);

	TIM_ARRPreloadConfig(TIM9, ENABLE); // ARPE??

	//	TIM_Cmd(TIM9, ENABLE);  //??TIM9

	TIM_ITConfig(TIM9, TIM_IT_Update, ENABLE); //允许定时器9更新中断
	TIM_Cmd(TIM9, DISABLE);					   //使能定时器9

	NVIC_InitStructure.NVIC_IRQChannel = TIM1_BRK_TIM9_IRQn;										 //定时器9中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER9_NVIC_IRQChannelPreemptionPriority; //抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER9_NVIC_IRQChannelSubPriority;				 //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

//定时器10定义PWM输出和开启中断 DOLLY
void TIM10_CH1_PWM_Init(u16 arr, u16 psc) // TIM10
{
	GPIO_InitTypeDef GPIO_InitStructure; //
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM10, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;	 // GPIOB8
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; //
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推完复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;   //上拉与否无所谓
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_TIM10);

	TIM_TimeBaseStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //
	TIM_TimeBaseStructure.TIM_Period = arr;						//??????
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM10, &TIM_TimeBaseStructure); //??????9

	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;			  // PWM1为正常占空比模式
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //互补输出允许
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;	  // HIGH为占空比高级性，此时占空比为29%，LOW则为反极性，占空比为80%
	TIM_OCInitStructure.TIM_Pulse = 0;							  //占空比数值

	TIM_OC1Init(TIM10, &TIM_OCInitStructure);

	TIM_OC1PreloadConfig(TIM10, TIM_OCPreload_Enable);

	TIM_ARRPreloadConfig(TIM10, ENABLE); // ARPE??

	//	TIM_Cmd(TIM9, ENABLE);  //??TIM9

	TIM_ITConfig(TIM10, TIM_IT_Update, ENABLE); //允许定时器更新中断
	TIM_Cmd(TIM10, DISABLE);					//使能定时器9

	NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_TIM10_IRQn;										  //定时器9中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER10_NVIC_IRQChannelPreemptionPriority; //抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER10_NVIC_IRQChannelSubPriority;				  //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

//定时器2定义PWM输出和开启中断 PAN
void TIM2_CH2_PWM_Init(u16 arr, u16 psc) // TIM2
{
    GPIO_InitTypeDef GPIO_InitStructure;//
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef  TIM_OCInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推完复用输出
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉与否无所谓
    GPIO_Init(GPIOB,&GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOB,GPIO_PinSource3,GPIO_AF_TIM2);

    TIM_TimeBaseStructure.TIM_Prescaler=psc;  //定时器分频
    TIM_TimeBaseStructure.TIM_CounterMode=TIM_CounterMode_Up; //
    TIM_TimeBaseStructure.TIM_Period=arr;   //??????
    TIM_TimeBaseStructure.TIM_ClockDivision=TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2,&TIM_TimeBaseStructure);//??????9

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1; //PWM1为正常占空比模式
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //互补输出允许
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; //HIGH为占空比高级性，此时占空比为29%，LOW则为反极性，占空比为80%
    TIM_OCInitStructure.TIM_Pulse=0;//占空比数值

    TIM_OC2Init(TIM2, &TIM_OCInitStructure);

    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM2,ENABLE);//ARPE??

    TIM_ITConfig(TIM2,TIM_IT_Update,ENABLE); //允许定时器9更新中断
    TIM_Cmd(TIM2,DISABLE); //使能定时器9

	NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;													 //定时器3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER2_NVIC_IRQChannelPreemptionPriority; //抢占优先级2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER2_NVIC_IRQChannelSubPriority;				 //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

//定时器3定义PWM输出和开启中断 TITL
void TIM3_CH2_PWM_Init(u16 arr, u16 psc) // TIM3
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;	 // GPIOA3
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; //
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推完复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;   //上拉与否无所谓
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);

	TIM_TimeBaseStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //
	TIM_TimeBaseStructure.TIM_Period = arr;						//??????
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure); //??????9

	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;			  // PWM1为正常占空比模式
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //互补输出允许
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;	  // HIGH为占空比高级性，此时占空比为29%，LOW则为反极性，占空比为80%
	TIM_OCInitStructure.TIM_Pulse = 0;							  //占空比数值

	TIM_OC2Init(TIM3, &TIM_OCInitStructure);

	TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);

	TIM_ARRPreloadConfig(TIM3, ENABLE); // ARPE??

	TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE); //允许定时器9更新中断
	TIM_Cmd(TIM3, DISABLE);					   //使能定时器9

	NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn;													 //定时器3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER3_NVIC_IRQChannelPreemptionPriority; //抢占优先级2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER3_NVIC_IRQChannelSubPriority;				 //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

//定时器5定义PWM输出和开启中断	TOWER
void TIM5_CH1_PWM_Init(u16 arr, u16 psc) // TIM5
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;	 // GPIOA3
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; //
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推完复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;   //上拉与否无所谓
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM5);

	TIM_TimeBaseStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //
	TIM_TimeBaseStructure.TIM_Period = arr;						//??????
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM5, &TIM_TimeBaseStructure); //??????9

	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;			  // PWM1为正常占空比模式
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //互补输出允许
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;	  // HIGH为占空比高级性，此时占空比为29%，LOW则为反极性，占空比为80%
	TIM_OCInitStructure.TIM_Pulse = 0;							  //占空比数值

	TIM_OC1Init(TIM5, &TIM_OCInitStructure);

	TIM_OC1PreloadConfig(TIM5, TIM_OCPreload_Enable);

	TIM_ARRPreloadConfig(TIM5, ENABLE); // ARPE??

	TIM_ITConfig(TIM5, TIM_IT_Update, ENABLE); //允许定时器9更新中断
	TIM_Cmd(TIM5, DISABLE);					   //使能定时器9

	NVIC_InitStructure.NVIC_IRQChannel = TIM5_IRQn;													 //定时器3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIMER5_NVIC_IRQChannelPreemptionPriority; //抢占优先级2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIMER5_NVIC_IRQChannelSubPriority;				 //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}
//定时器4定义PWM输出和开启中断	FOLLOW_FOCUS
void TIM4_CH1_PWM_Init(u16 arr, u16 psc) // TIM4
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;	 // GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; //
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推完复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;   //上拉与否无所谓
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4);

	TIM_TimeBaseStructure.TIM_Prescaler = psc;					//定时器分频
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //
	TIM_TimeBaseStructure.TIM_Period = arr;
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;			  // PWM1为正常占空比模式
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //互补输出允许
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;	  // HIGH为占空比高级性，此时占空比为29%，LOW则为反极性，占空比为80%
	TIM_OCInitStructure.TIM_Pulse = 0;							  //占空比数值

	TIM_OC1Init(TIM4, &TIM_OCInitStructure);

	TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);

	TIM_ARRPreloadConfig(TIM4, ENABLE); //使能

	TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE); //允许定时器更新中断
	TIM_Cmd(TIM4, DISABLE);					   //使能定时器

	NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;																  //定时器中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = FOLLOW_FOCUS_TIMER4_NVIC_IRQChannelPreemptionPriority; //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = FOLLOW_FOCUS_TIMER4_NVIC_IRQChannelSubPriority;				  //子优先级
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

//心跳定时器中断服务函数
// void TIM4_IRQHandler(void)//1mS中断一次
//{
//    if(TIM_GetITStatus(TIM4,TIM_IT_Update)==SET) //溢出中断
//    {
int send_time_cont=0;
extern u8 lora_rev_flag; 
void TIM8_BRK_TIM12_IRQHandler(void) // 1mS中断一次
{
	if (TIM_GetITStatus(TIM12, TIM_IT_Update) == SET) //溢出中断
	{
		TIM_ClearITPendingBit(TIM12, TIM_IT_Update); //清除中断标志位

		timer_handle();
		cs_time[0]++;
		Addr_Entry_Device_Handle();	   //多设备切换
		point_switch_handle();		   //位置全部相同的预置点切换
//		if( lora_senddata_daley ==1)
//		{
//			send_time_cont++;
//			if(send_time_cont >=5)
//			{
//				lora_senddata_daley=0;
//				send_time_cont =0;
//						lora_data_tx.head = 0xA5;
//						if( lora_data_tx.head == 0xA5){
//							uint8_t BuffLen = 0;
//							BuffLen = sizeof(lora_txdata_type_t);
//							memcpy(LoraTxBuf,&lora_data_tx,BuffLen);
//							LoraTxBuf[BuffLen-1]=Tx_Check_Sums(LoraTxBuf,BuffLen-1);
//							if(lora_reg.init_ok == 1 ){
//								LOAR_DMA_tx(LoraTxBuf,BuffLen);//Lora传输返回数据
//								lora_data_tx.back_tmp=0;
//							}
//						}
//			}
//		}
		
//		{	//球机操作
//			if (UE155.go_point_flag) //在写入运行时间后，启动运行到相应关键帧
//			{
//				UE155_time++;
//				if (UE155_time > 20) //间隔20MS
//				{
//					UE155_GO_POINT();			//通过422发送指令给摄影机指定镜头位置？
//					UE155_time = 0;
//					UE155.go_point_flag = 0;

//					UE155.going_point_flag = 1; //运行时间计数
//					UE155.i_going_point_flag = 0;
//				}
//			}

//			if (UE155.Check_wiring) //检测是否连接球机
//			{
//				UE155.i_Check_wiring++;
//				if (UE155.i_Check_wiring > 1000)
//				{
//					UE155_Get_Information();
//					UE155.i_Check_wiring = 0;
//				}
//			}

//			if (UE155.tx_stop_422_flag) //发送信号到球机，超时则信号复位
//			{
//				UE155.i_stop_422_flag++;
//				if (UE155.i_stop_422_flag > 40) // 40MS
//				{
//					UE155.i_stop_422_flag = 0;
//					UE155.tx_stop_422_flag = 0;
//					UE155.Check_wiring = 1;
//					UE155.On_off = 0;
//				}
//			}
//			//////////
//		}
		//////////////
//		{ //外置跟焦器
//			#if FOLLOW_FOCUS_ENABLE	//无刷直流电机版跟焦器
//			FollowFocus1.tick++;
//			FollowFocus1.FollowFocusTxErrorTime++;
//			
//			if (FollowFocus1.FollowFocusTxErrorTime > 3000 )	 // 是否断开连接计时
//			{
//				FollowFocus1.FollowFocusTxErrorTime = 0;

//				FollowFocus1.FollowFocusAddress[0] = 0;
//				FollowFocus1.FollowFocusAddress[1] = 0;
//				FollowFocus1.FollowFocusAngle = 0xFFFFFFFF;
//				FollowFocus1.FollowFocusMaxAngle = 0xFFFFFFFF;
//				FollowFocus1.FollowFocusMinAngle = 0xFFFFFFFF;
//				FollowFocus1.FollowFocusConectFlag = 0;

//				FollowFocus1.FollowFocusCommandFlag = 0;

//				FollowFocus1.FollowFocusMinAngleAndMaxAngleSetFlag = 0;
//				FollowFocus1.FollowFocusMinAngleFlag = 0;
//				FollowFocus1.FollowFocusMaxAngleFlag = 0;
//				FollowFocus1.FollowFocusReaReadyOk = 0;
//			}
//			#endif
//			
//			#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE	//步进电机版跟焦器
//			usart_state.tick++;
//			#endif
//		}

		//////////////////////
		{ //大疆稳定器同步运动处理接口
			camera_stabilizer_sys_run_package_handle();
		}
		{ //大疆稳定器跟焦器同步心跳时钟
			DJI_SDK_DATA.tick++;
		}
		
		// 大疆稳定器数据下发
		{
			/*
			// 大疆稳定器跟焦器同步运动
			{
				DJI_SDK_DATA.tick++;
				if( DJI_SDK_DATA.follow_focus_syschronous_movement_state == 0x10 )
				{
					DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time++;
					if( DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time > DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value )
					{
						DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time = 0;
						if( DJI_SDK_DATA.follow_focus_syschronous_movement_direction == 1 )
						{
							if( DJI_SDK_DATA.follow_focus_syschronous_movement_current_position >= DJI_SDK_DATA.follow_focus_syschronous_movement_target_position )
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
								DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
								DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
								if(DJI_SDK_DATA.follow_focus_one_move_state == 5)DJI_SDK_DATA.follow_focus_one_move_state = 2;
								if(DJI_SDK_DATA.follow_focus_one_move_state == 0xF0)DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
							}
							else
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position += DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale;
								if( DJI_SDK_DATA.follow_focus_syschronous_movement_current_position > 0xFFF ){
									DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
									DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
									DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
									if(DJI_SDK_DATA.follow_focus_one_move_state == 5)DJI_SDK_DATA.follow_focus_one_move_state = 2;
									if(DJI_SDK_DATA.follow_focus_one_move_state == 0xF0)DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
								}
							}
						}
						if( DJI_SDK_DATA.follow_focus_syschronous_movement_direction == 2 )
						{
							if( DJI_SDK_DATA.follow_focus_syschronous_movement_current_position <= DJI_SDK_DATA.follow_focus_syschronous_movement_target_position )
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
								DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
								DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
								if(DJI_SDK_DATA.follow_focus_one_move_state == 5)DJI_SDK_DATA.follow_focus_one_move_state = 2;
								if(DJI_SDK_DATA.follow_focus_one_move_state == 0xF0)DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
							}
							else
							{
								if( DJI_SDK_DATA.follow_focus_syschronous_movement_current_position < DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale )
								{
									DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
									DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
									DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
									if(DJI_SDK_DATA.follow_focus_one_move_state == 5){
										DJI_SDK_DATA.follow_focus_one_move_state = 2;
									}
									if(DJI_SDK_DATA.follow_focus_one_move_state == 0xF0)DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
								}
								else
								{
									DJI_SDK_DATA.follow_focus_syschronous_movement_current_position -= DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale;
								}

							}
						}
						Camera_Stabilizer_Follow_Focus_Motor_Control(0x01,0x00,0x02,(unsigned short)DJI_SDK_DATA.follow_focus_syschronous_movement_current_position);
					}
				}
			}

			///////////////////////////
			// 大疆稳定器CAN数据下发
			{
				unsigned char Tmp = 0;
				for( Tmp = 0; Tmp < 1; Tmp ++){
					if( DJI_SDK_TX.TxFlag )
					{
						DJI_SDK_TX.TxFlagIntervalTime++;

						if( DJI_SDK_TX.TxFlagIntervalTime > 3 )	// 2ms,1000Kps大概9帧数据,足够通信速率了,4800
						{
							DJI_SDK_TX.TxFlagIntervalTime = 0;

							if( DJI_SDK_TX.TxSendDataPos < DJI_SDK_TX.TxDataLen ){
								if( SDKBuff_Tx[DJI_SDK_TX.TxSendDataPos] == 0xAA ){
									unsigned short lenTmp = 0;
									lenTmp |= SDKBuff_Tx[DJI_SDK_TX.TxSendDataPos+1];
									lenTmp |= SDKBuff_Tx[DJI_SDK_TX.TxSendDataPos+2]<<8;
									DJI_SDK_TX.NewSendCommandLen += lenTmp;
								}
								if( DJI_SDK_TX.TxSendDataPos < (DJI_SDK_TX.NewSendCommandLen - 8) )
								{
									CAN1_Send_Msg(SDKBuff_Tx+DJI_SDK_TX.TxSendDataPos,8);
									DJI_SDK_TX.TxSendDataPos += 8;
								}else{
									unsigned short lenTmp = 0;
									lenTmp = DJI_SDK_TX.NewSendCommandLen-DJI_SDK_TX.TxSendDataPos;
									CAN1_Send_Msg(SDKBuff_Tx+DJI_SDK_TX.TxSendDataPos,lenTmp);
									DJI_SDK_TX.TxSendDataPos += lenTmp;
								}
							}
							else{
								DJI_SDK_TX.TxFlag = 0;
								DJI_SDK_TX.TxDataLen = 0;
								DJI_SDK_TX.TxSendDataPos = 0;
								DJI_SDK_TX.NewSendCommandLen = 0;
							}
						}
					}
				}
			}
			///////////////////////
			*/
		}

		{ //断开连接
			i_RX++;
			// STARTGTIME_ 0325
			if (i_RX >= 1000)			//lora 断开连接，收不到数据的时候，停车，数据复位
			{
				if (RX_on_flage == 0)
				{
					RX_on_flage = 1;
					lora_data_rx.ad_val.dolly = 127;
					lora_data_rx.ad_val.tower = 127;
					lora_data_rx.ad_val.pan = 127;	//记录
					lora_data_rx.ad_val.titl = 127; //记录
					lora_data_rx.ad_val.roll = 127;
					
					if(lora_rev_flag ==1)					//无线连接过又断开
					{
						lora_rev_flag =0;
						System_Reset();
					}
					
					// STARTGTIME_ 0319
					{											  //遥控器突然断电，运行停止
						u8 temp[32] = {'#', 'R', '0', '9', 0x0D}; // UPVS
						run_stucture.run_auto = 0;				  //往返运行标志清零		//往返运行标志
						lora_data_tx.decode.is_on_running = 0;
						run_stucture.go_p1_flag = 0;
						run_stucture.go_p2_flag = 0;
						run_stucture.go_p3_flag = 0;
						run_stucture.go_p4_flag = 0;
						// STARTGTIME_ 0323    修复A、B点与定点冲突问题
						run_stucture.go_left_flag = 0;
						run_stucture.go_right_flag = 0;
						// ENDGTIME_ 0323
						temp[1] = 'P';
						temp[2] = '5';
						temp[3] = '0';
						temp[4] = 0x0D;
						DMA_tx5(temp, 5); //云台停止
						UE155.stop_flage = 1;

						if (dolly.Run_I_C == 0 || dolly.Run_I_C == 1)
						{
							run_stucture.ON = 0;
							TIM_Cmd(TIM10, DISABLE); //使能定时器   //change by hwz 20230308
							dolly.lead = 0;
							dolly.set = 0;
							dolly.dec = 0; //车停止
							dolly.acc = 0;
							dolly.ON = 0; //车停止
							dolly.I_C = 0;
							dolly.yg_on = 0;
						}
						else
						{
							if (run_stucture.ON) //车停止
							{
								if (dolly.lead)
								{
									dolly.dec = 1; //车停止
									dolly.I_C = 0;
								}
								else if (pan.lead)
								{
									pan.dec = 1;
									pan.I_C = 0;
								}
								else if (titl.lead)
								{
									titl.dec = 1;
									titl.I_C = 0;
								}
							}
						}
					}
				}
			}
			if (i_RX >= 2000)
			{ //再次停止,预防第一次未停止
				if (RX_sec_time_on_flage == 0)
				{
					RX_sec_time_on_flage = 1;
					{ //关闭定时器,停止运动
						TIM_Cmd(TIM2, DISABLE);
						TIM_Cmd(TIM3, DISABLE);
						TIM_Cmd(TIM5, DISABLE);
						TIM_Cmd(TIM10, DISABLE);			//change by hwz 20230308
					}
					{ //清除 dolly 标志
						dolly.yg_on = 0;
						dolly.acc = 0;
						dolly.dec = 0;
						dolly.lead = 0;
						dolly.set = 0;
						dolly.ON = 0;
						dolly.I_C = 0;
						dolly.Run_I_C = 0;
					}
					{ //清除 pan 标志
						pan.yg_on = 0;
						pan.acc = 0;
						pan.dec = 0;
						pan.lead = 0;
						pan.set = 0;
						pan.ON = 0;
						pan.I_C = 0;
						pan.Run_I_C = 0;
					}
					{ //清除 titl 标志
						titl.yg_on = 0;
						titl.acc = 0;
						titl.dec = 0;
						titl.lead = 0;
						titl.set = 0;
						titl.ON = 0;
						titl.I_C = 0;
						titl.Run_I_C = 0;
					}
					{ //清除 tower 标志
						tower.yg_on = 0;
						tower.acc = 0;
						tower.dec = 0;
						tower.lead = 0;
						tower.set = 0;
						tower.ON = 0;
						tower.I_C = 0;
						tower.Run_I_C = 0;
					}
					{
						u8 temp[32] = {'#', 'R', '0', '9', 0x0D}; // UPVS
						temp[1] = 'P';
						temp[2] = '5';
						temp[3] = '0';
						temp[4] = 0x0D;
						DMA_tx5(temp, 5); //云台停止
						UE155.stop_flage = 1;
					}
					{ //清除运动标志
						run_stucture.go_p1_flag = 0;
						run_stucture.go_p2_flag = 0;
						run_stucture.go_p3_flag = 0;
						run_stucture.go_p4_flag = 0;
						run_stucture.go_left_flag = 0;
						run_stucture.go_right_flag = 0;
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						run_stucture.run_auto = 0;
						run_stucture.run_reverse = 0;
						run_stucture.stop_and_run = 0;
						run_stucture.syn_flag = 0;
						run_stucture.auto_start_flag = 0;
						run_stucture.ON = 0;
						run_stucture.run_auto = 0; //往返运行标志清零
					}
					{ //摇杆值复位
						lora_data_rx.ad_val.dolly = 127;
						lora_data_rx.ad_val.tower = 127;
						lora_data_rx.ad_val.pan = 127;	//记录
						lora_data_rx.ad_val.titl = 127; //记录
						lora_data_rx.ad_val.roll = 127;
					}
				}
			}
			if (i_RX >= 3000)
			{
				i_RX = 3000;
			}
		}
		////////////
		{ //自动运行切换点
			if (run_stucture.auto_start_flag) //定时器计数，延时后继续自动运行
			{
				run_stucture.i_auto_start++;
				if ( run_stucture.i_auto_start >= run_stucture.auto_wait_time && point_switch_struct.state == 0) // 停顿后,继续运行
				{
					run_stucture.i_auto_start = 0;
					run_stucture.auto_start_flag = 0;
					to_and_fro_movement();
				}
				else
					;
			}
			else
				;
		}
		//////////////////
	}
}

//定时器7中断服务函数 大疆稳定器数据推送
unsigned short int focus_ad_value_tmp = 0;
void TIM7_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM7, TIM_IT_Update) == SET) //溢出中断
	{
		TIM_ClearITPendingBit(TIM7, TIM_IT_Update); //清除中断标志位
		timer7.tim7_time++;
		timer7.tim7_sys_time++;

		if (timer7.tim7_time >= 30) // 跟焦器数据推送速率，3ms推送一次
		{
			timer7.tim7_time = 0;
			if (DJI_SDK_TX.TxFlag == 0 && timer7.command_times)
			{
				timer7.command_times--;
				timer7.camera_stabilizer_follow_focus_control = 1;
			}
			else
			{
				if (timer7.command_times == 0)
				{
					focus_record_data_change = 0;
					timer7.camera_stabilizer_follow_focus_control = 0;
				}
			}
		}
		if (timer7.tim7_sys_time >= 30)
		{
			if (timer7.camera_stabilizer_follow_focus_sys_control == 3)
			{
				timer7.command_sys_times--;
				timer7.camera_stabilizer_follow_focus_sys_control = 2;
				if (timer7.command_sys_times == 0)
				{
					timer7.camera_stabilizer_follow_focus_sys_control = 0;
				}
			}
		}
	
		// 大疆稳定器
		{	
			// 大疆稳定器跟焦器同步运动
			{
				if (DJI_SDK_DATA.follow_focus_syschronous_movement_state == 0x10)
				{
					if (timer7.camera_stabilizer_follow_focus_sys_control == 0)
					{
						timer7.command_sys_times = 10;
						timer7.camera_stabilizer_follow_focus_sys_control = 1;
						// DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time = (DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value * (1000 / 100));
					}
				}
				if (DJI_SDK_DATA.follow_focus_syschronous_movement_state == 0x10)
				{
					DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time++;
					if ((DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time > (DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value * (1000 / 100))) && (timer7.camera_stabilizer_follow_focus_sys_control == 1))
					{
						DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time = 0;
						if (DJI_SDK_DATA.follow_focus_syschronous_movement_direction == 1) // 加
						{
							if ((unsigned short int)DJI_SDK_DATA.follow_focus_syschronous_movement_current_position >= DJI_SDK_DATA.follow_focus_syschronous_movement_target_position)
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = (float)DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
								DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
								DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
								// DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
							}
							else
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position += DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale;
								if ((unsigned short int)DJI_SDK_DATA.follow_focus_syschronous_movement_current_position >= 0xFFF)
								{
									DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
									DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
									DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
									// DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
								}
							}
						}
						if (DJI_SDK_DATA.follow_focus_syschronous_movement_direction == 2) // 减
						{
							if ((unsigned short int)DJI_SDK_DATA.follow_focus_syschronous_movement_current_position <= DJI_SDK_DATA.follow_focus_syschronous_movement_target_position)
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = (float)DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
								DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
								DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
								// DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
							}
							else
							{
								DJI_SDK_DATA.follow_focus_syschronous_movement_current_position -= DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale;
								if (DJI_SDK_DATA.follow_focus_syschronous_movement_current_position <= 0)
								{
									DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_syschronous_movement_target_position;
									DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 0;
									DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
									// DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
								}
							}
						}
						timer7.camera_stabilizer_follow_focus_sys_control = 2;
					}
					if (timer7.camera_stabilizer_follow_focus_sys_control == 2)
					{
						if (DJI_SDK_TX.TxFlag == 0)
						{
							if (Check_v_AD_chuange_focus(focus_ad_value_tmp, (unsigned short)DJI_SDK_DATA.follow_focus_syschronous_movement_current_position))
							{
								focus_ad_value_tmp = (unsigned short)DJI_SDK_DATA.follow_focus_syschronous_movement_current_position;
							}
		//					Camera_Stabilizer_Follow_Focus_Motor_Control(0x01, 0x00, 0x02, focus_ad_value_tmp);
							timer7.camera_stabilizer_follow_focus_sys_control = 3;
							timer7.tim7_sys_time = 0;
						}
					}
				}
			}

			// 大疆稳定器CAN数据下发
			{
				unsigned char Tmp = 0;
				for (Tmp = 0; Tmp < 1; Tmp++)
				{
					if (DJI_SDK_TX.TxFlag)
					{
						DJI_SDK_TX.TxFlagIntervalTime++;
						if (DJI_SDK_TX.TxFlagIntervalTime > 3)
						{
							DJI_SDK_TX.TxFlagIntervalTime = 0;
							if (DJI_SDK_TX.TxSendDataPos < DJI_SDK_TX.TxDataLen)
							{
								if (SDKBuff_Tx[DJI_SDK_TX.TxSendDataPos] == 0xAA)
								{
									unsigned short lenTmp = 0;
									lenTmp |= SDKBuff_Tx[DJI_SDK_TX.TxSendDataPos + 1];
									lenTmp |= SDKBuff_Tx[DJI_SDK_TX.TxSendDataPos + 2] << 8;
									DJI_SDK_TX.NewSendCommandLen += lenTmp;
								}
								if (DJI_SDK_TX.TxSendDataPos < (DJI_SDK_TX.NewSendCommandLen - 8))
								{
									CAN1_Send_Msg(SDKBuff_Tx + DJI_SDK_TX.TxSendDataPos, 8);
									DJI_SDK_TX.TxSendDataPos += 8;
								}
								else
								{
									unsigned short lenTmp = 0;
									lenTmp = DJI_SDK_TX.NewSendCommandLen - DJI_SDK_TX.TxSendDataPos;
									CAN1_Send_Msg(SDKBuff_Tx + DJI_SDK_TX.TxSendDataPos, lenTmp);
									DJI_SDK_TX.TxSendDataPos += lenTmp;
								}
							}
							else
							{
								DJI_SDK_TX.TxFlag = 0;
								DJI_SDK_TX.TxDataLen = 0;
								DJI_SDK_TX.TxSendDataPos = 0;
								DJI_SDK_TX.NewSendCommandLen = 0;
							}
						}
					}
				}
			}
		}
		/////////////
	}
}
extern uint8_t last_syn_flag;
// void TIM1_BRK_TIM9_IRQHandler(void) //中断计数和控制电机停止
void TIM1_UP_TIM10_IRQHandler(void)
{

	if (TIM_GetITStatus(TIM10, TIM_IT_Update) == SET) //溢出中断
	{
		TIM_ClearITPendingBit(TIM10, TIM_IT_Update); //清除中断标志位

		if (dolly.dir)
			dolly.position++;
		else
			dolly.position--;
		
			if(dog_dog==1) //用于限位开关感应
			{
				dolly.p1=dolly.p1+1;
				dolly.p2=dolly.p2+1;
				dolly.p3=dolly.p3+1;
				dolly.p4=dolly.p4+1;
				dolly.pleft=dolly.pleft+1;
				dolly.pright=dolly.pright+1;
				dolly_limit_point.A_position=dolly_limit_point.A_position+1;					
				dolly_limit_point.B_position=dolly_limit_point.B_position+1;
			}
			if(dog_dog2==1) //用于限位开关感应
			{
				dolly.p1=dolly.p1-1;
				dolly.p2=dolly.p2-1;
				dolly.p3=dolly.p3-1;
				dolly.p4=dolly.p4-1;
				dolly.pleft=dolly.pleft-1;
				dolly.pright=dolly.pright-1;
				dolly_limit_point.A_position=dolly_limit_point.A_position-1;					
				dolly_limit_point.B_position=dolly_limit_point.B_position-1;					
			}			
		////////////限位区///////////////
		if (run_stucture.ON == 0 && run_stucture.run_auto == 0) //摇杆控制
		{
			
				
			if( dolly_limit_point.A_set && dolly_limit_point.B_set ){	//限位区处理
				
				if( dolly.position <= dolly_limit_point.A_dec_position ){	// dolly.dir = 0
					dolly_limit_point.A_dec = 1;
				}
				if( dolly.position >= dolly_limit_point.B_dec_position ){	// dolly.dir = 1
					dolly_limit_point.B_dec = 1;
				}
				
				if( dolly.position <= dolly_limit_point.A_position ){	// dolly.dir = 0
					dolly_limit_point.A_stop = 1;
				}
				if( dolly.position >= dolly_limit_point.B_position ){	// dolly.dir = 1
					dolly_limit_point.B_stop = 1;
				}
			
				{	
					if( !dolly.dir ){
						dolly_limit_point.B_dec = 0;
						dolly_limit_point.B_stop = 0;
						if( dolly_limit_point.A_dec == 1 ){
							dolly_limit_point.S_DRC_Tmp = m_distance(dolly.position,dolly_limit_point.A_position);
							dolly_limit_point.I_C_Tmp = (dolly_limit_point.S_DRC_Tmp*100)/dolly_limit_point.S_DRC;
							dolly_limit_point.Limit_I_C = dolly_limit_point.I_C_*dolly_limit_point.I_C_Tmp/100;
							if( dolly_limit_point.Limit_I_C <= 5)dolly_limit_point.Limit_I_C = 5; 
							if( dolly_limit_point.Limit_I_C >= dolly_limit_point.I_C_ )dolly_limit_point.Limit_I_C = dolly_limit_point.I_C_; 
							if( dolly.Run_I_C >= dolly_limit_point.Limit_I_C ){
								dolly.acc = 0;
								dolly.dec = 1;
								dolly.I_C = dolly_limit_point.Limit_I_C;
							}
						}
						if( dolly_limit_point.A_stop){
							dolly.acc = 0;
							dolly.dec = 0;
							TIM_Cmd(TIM10, DISABLE);		//change by hwz 20230308
							dolly.yg_on = 0;
							dolly.ON = 0;
							Record_data.dolly = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
						}
					}else{
						dolly_limit_point.A_dec = 0;
						dolly_limit_point.A_stop = 0;
						if( dolly_limit_point.B_dec == 1 ){
							dolly_limit_point.S_DRC_Tmp = m_distance(dolly.position,dolly_limit_point.B_position);
							dolly_limit_point.I_C_Tmp = (dolly_limit_point.S_DRC_Tmp*100)/dolly_limit_point.S_DRC;
							dolly_limit_point.Limit_I_C = dolly_limit_point.I_C_*dolly_limit_point.I_C_Tmp/100;
							if( dolly_limit_point.Limit_I_C <= 5)dolly_limit_point.Limit_I_C = 5; 
							if( dolly_limit_point.Limit_I_C >= dolly_limit_point.I_C_ )dolly_limit_point.Limit_I_C = dolly_limit_point.I_C_; 
							if( dolly.Run_I_C >= dolly_limit_point.Limit_I_C ){
								dolly.acc = 0;
								dolly.dec = 1;
								dolly.I_C = dolly_limit_point.Limit_I_C;
							}
						}
						if( dolly_limit_point.B_stop){
							dolly.acc = 0;
							dolly.dec = 0;
							TIM_Cmd(TIM10, DISABLE);		//change by hwz 20230308
							dolly.yg_on = 0;
							dolly.ON = 0;
							Record_data.dolly = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
						}
					}
				}
			}
			//限位区处理
			///////////////////////////////////////
		}else{	// 自动运行
		
				
			if( dolly.lead )
			{
				if( dolly.position == dolly.p_DRC ){
					if ( run_stucture.synchronous_run.run_no_stop == 1 ){	//连续运行切换点
						no_stop_go_point_switch();
					}
					else{
						dolly.dec = 1;
						dolly.I_C = 1; // 0则停止，1则运行到位置再停止
					}
				}
				
				if( run_stucture.synchronous_run.run_no_stop == 0 )
				{
					if( dolly.position == dolly.go_p )
					{	//停止点
						dolly.acc = 0;
						dolly.dec = 1;
						dolly.I_C = 0; // 0则停止，1则运行到位置再停止
						
						// 自复位电位器控制变焦
						Follow_Focus_Synchronous_Movement_Over();

						// 大疆稳定器同步运动结束
						Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
						DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
						DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位
						
						if ( run_stucture.run_auto )
						{
							run_stucture.ON = 0;
							
							{
								run_stucture.auto_wait_time = 2000 + 1800*Record_data.v_dolly/4095;
							}
							
							if (run_stucture.go_p1_flag) //发送位置到遥控器
							{
								run_stucture.At_PA = 1;
								run_stucture.At_PB = 0;
								run_stucture.At_PC = 0;
								run_stucture.At_PD = 0;
								run_stucture.At_PLEFT = 0;
								run_stucture.At_PRIGHT = 0;
								if (run_stucture.run_auto){
									run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
									run_stucture.i_auto_start = 0;
								}
							}
							else if (run_stucture.go_p2_flag) //发送位置到遥控器
							{
								run_stucture.At_PA = 0;
								run_stucture.At_PB = 1;
								run_stucture.At_PC = 0;
								run_stucture.At_PD = 0;
								run_stucture.At_PLEFT = 0;
								run_stucture.At_PRIGHT = 0;
								if (run_stucture.run_auto){
									run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
									run_stucture.i_auto_start = 0;
								}
							}
							else if (run_stucture.go_p3_flag) //发送位置到遥控器
							{
								run_stucture.At_PA = 0;
								run_stucture.At_PB = 0;
								run_stucture.At_PC = 1;
								run_stucture.At_PD = 0;
								run_stucture.At_PLEFT = 0;
								run_stucture.At_PRIGHT = 0;
								if (run_stucture.run_auto){
									run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
									run_stucture.i_auto_start = 0;
								}
							}
							else if (run_stucture.go_p4_flag) //发送位置到遥控器
							{
								run_stucture.At_PA = 0;
								run_stucture.At_PB = 0;
								run_stucture.At_PC = 0;
								run_stucture.At_PD = 1;
								run_stucture.At_PLEFT = 0;
								run_stucture.At_PRIGHT = 0;
								if (run_stucture.run_auto){
									run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
									run_stucture.i_auto_start = 0;
								}
							}
							else if (run_stucture.go_left_flag)
							{
								run_stucture.At_PA = 0;
								run_stucture.At_PB = 0;
								run_stucture.At_PC = 0;
								run_stucture.At_PD = 0;
								run_stucture.At_PLEFT = 1;
								run_stucture.At_PRIGHT = 0;
								if (run_stucture.run_auto){
									run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
									run_stucture.i_auto_start = 0;
								}
							}
							else if (run_stucture.go_right_flag)
							{
								run_stucture.At_PA = 0;
								run_stucture.At_PB = 0;
								run_stucture.At_PC = 0;
								run_stucture.At_PD = 0;
								run_stucture.At_PLEFT = 0;
								run_stucture.At_PRIGHT = 1;
								if (run_stucture.run_auto){
									run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
									run_stucture.i_auto_start = 0;
								}
							}
							run_stucture.go_p1_flag = 0;
							run_stucture.go_p2_flag = 0;
							run_stucture.go_p3_flag = 0;
							run_stucture.go_p4_flag = 0;
							run_stucture.go_left_flag = 0;
							run_stucture.go_right_flag = 0;
						}
					}
				}			
			}
			

		}
		
		
		///////电机加减速///////////
								/////////////////////////////
		if (dolly.acc) //加速
		{
			dolly.C_inter_T++;						//中断计数
			if (dolly.C_inter_T >= dolly.T_inter_T ) //达到10ms的中断次数则增加速度
			{
				dolly.C_inter_T = 0; //计数清零
				dolly.Run_I_C++;	 //当前速度计数
				dolly.T_inter_T = 20 * dolly.Run_I_C / 100 + 1; //更新下次中断计数
				dolly.M_N_MAX = 4000000 / (20 * dolly.Run_I_C); //重装载值计算
				SetPWM(dolly.M_N_MAX);
				if (dolly.Run_I_C >= dolly.I_C) //运行到目标速度
				{
					dolly.acc = 0;
					cs_time[1] = cs_time[0];
				}
				
				if (dolly.lead) //主轴,引领副轴运动
				{
					if (pan.set)
					{
						pan.M_N_MAX = dolly.M_N_MAX * dolly.S / pan.S;
						SetPWM2(pan.M_N_MAX);
					}
					if (titl.set)
					{
						titl.M_N_MAX = dolly.M_N_MAX * dolly.S / titl.S;
						SetPWM3(titl.M_N_MAX);
					}
					if (follow_focus_zoom.set)
					{
						follow_focus_zoom.M_N_MAX = dolly.M_N_MAX * dolly.S / follow_focus_zoom.S;
						SetPWM4(follow_focus_zoom.M_N_MAX);
					}
					if (tower.set)
					{
						tower.M_N_MAX = dolly.M_N_MAX * dolly.S / tower.S;
						SetPWM5(tower.M_N_MAX);
					}
				}
			}
		}
		else if (dolly.dec)
		{
			dolly.C_inter_T++;
			if (dolly.C_inter_T >= dolly.T_inter_T) //更新下一个速度
			{
				dolly.C_inter_T = 0;
				if ( dolly.Run_I_C >= dolly.I_C ) //未到指定速度
				{
					if (dolly.Run_I_C != 0)
						dolly.Run_I_C--;

					if (dolly.Run_I_C > 0) //防止除以0;
					{
						if (run_stucture.ON == 1 && run_stucture.run_auto == 1)		//自动运行
							dolly.M_N_MAX = 4000000 / (20 * dolly.Run_I_C);	//重装载值计算
						else
							dolly.M_N_MAX = 4000000 / (10 * dolly.Run_I_C);	//重装载值计算
						dolly.T_inter_T = 20 * dolly.Run_I_C / 100 + 1;	//更新下次中断计数			//add by hwz,加剧减速
						SetPWM(dolly.M_N_MAX);

						if (dolly.lead) //主轴,引领副轴运动
						{
							if (pan.set)
							{
								pan.M_N_MAX = dolly.M_N_MAX * dolly.S / pan.S;
								SetPWM2(pan.M_N_MAX);
							}
							if (titl.set)
							{
								titl.M_N_MAX = dolly.M_N_MAX * dolly.S / titl.S;
								SetPWM3(titl.M_N_MAX);
							}
							if (follow_focus_zoom.set)
							{
								follow_focus_zoom.M_N_MAX = dolly.M_N_MAX * dolly.S/ follow_focus_zoom.S;
								SetPWM4(follow_focus_zoom.M_N_MAX);
							}
							if (tower.set)
							{
								tower.M_N_MAX = dolly.M_N_MAX * dolly.S / tower.S;
								SetPWM5(tower.M_N_MAX);
							}
						}
					}
					if (dolly.Run_I_C == dolly.I_C) //减速到目标速度
					{
						dolly.dec = 0;
						if (dolly.I_C == 0) // 1.摇杆控制时目标速度为0则停止，并复位摇杆;2.停止往返时，复位并启动
						{
							TIM_Cmd(TIM10, DISABLE);			//change by hwz
							dolly.yg_on = 0;
							dolly.ON = 0;
							Record_data.dolly = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作

							if (dolly.lead)
							{
								run_stucture.ON = 0;
								dolly.set = 0;
								dolly.lead = 0;

								if (pan.set)
								{
									pan.set = 0;
									pan.ON = 0;
									pan.yg_on = 0;
									TIM_Cmd(TIM2, DISABLE);
								}
								if (titl.set)
								{
									titl.set = 0;
									titl.ON = 0;
									titl.yg_on = 0;
									TIM_Cmd(TIM3, DISABLE);
								}
								if (follow_focus_zoom.set)
								{
									follow_focus_zoom.set = 0;
									follow_focus_zoom.ON = 0;
									follow_focus_zoom.yg_on = 0;
									TIM_Cmd(TIM4, DISABLE);
								}
								if (tower.set)
								{
									tower.set = 0;
									tower.ON = 0;
									tower.yg_on = 0;
									TIM_Cmd(TIM5, DISABLE);
								}
							}
						}
					}
				}	
			}
		}
		
	}
}

// PAN轴
void TIM2_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET) //溢出中断
	{
		if (pan.dir)
			pan.position++;
		else
			pan.position--;
		TIM_ClearITPendingBit(TIM2, TIM_IT_Update); //清除中断标志位

		if (pan.lead)
		{
			if (pan.position == pan.p_DRC) //到达减速位置,开始减速
			{
				if (run_stucture.synchronous_run.run_no_stop == 1)
				{
					run_stucture.synchronous_run.point_switch = 1;
				}
				else
				{
					pan.dec = 1;
					pan.I_C = 1; // 0则停止，1则运行到位置再停止
				}
			}
		}
		if (pan.set)
		{
			if (pan.position == pan.go_p && run_stucture.stop_and_run == 0) //到达目标位置停止,如其它轴已复位，参数复位
			{
				pan.acc = 0;
				pan.dec = 1;
				pan.I_C = 0;

				// 自复位电位器控制变焦
				Follow_Focus_Synchronous_Movement_Over();

				// 大疆稳定器同步运动结束
				Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
				DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
				DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位
				
				if ( run_stucture.run_auto )
				{
					run_stucture.ON = 0;
					if (run_stucture.go_p1_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 1;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto){
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p2_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 1;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto){
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p3_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 1;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto){
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p4_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 1;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto){
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_left_flag)
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 1;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto){
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_right_flag)
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 1;
						if (run_stucture.run_auto){
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					run_stucture.go_left_flag = 0;
					run_stucture.go_right_flag = 0;
					run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				}
			}
		}

		//////////////////////////////////////////
		if (pan.acc) //加速
		{
			pan.C_inter_T++;					//中断计数
			if (pan.C_inter_T >= pan.T_inter_T) //达到10ms的中断次数则增加速度
			{
				pan.C_inter_T = 0;							//计数清零
				pan.Run_I_C++;								//当前速度计数
				pan.T_inter_T = 20 * pan.Run_I_C / 100 + 1; //更新下次中断计数
				pan.M_N_MAX = 4000000 / (20 * pan.Run_I_C); //重装载值计算
				if (pan.lead)								//主轴
				{
					if (dolly.set)
					{
						dolly.M_N_MAX = pan.M_N_MAX * pan.S / dolly.S;
						SetPWM(dolly.M_N_MAX);
					}
					if (titl.set)
					{
						titl.M_N_MAX = pan.M_N_MAX * pan.S / titl.S;
						SetPWM3(titl.M_N_MAX);
					}
					if (follow_focus_zoom.set)
					{
						follow_focus_zoom.M_N_MAX = pan.M_N_MAX * pan.S / follow_focus_zoom.S;
						SetPWM4(follow_focus_zoom.M_N_MAX);
					}
					if (tower.set)
					{
						tower.M_N_MAX = pan.M_N_MAX * pan.S / tower.S;
						SetPWM5(tower.M_N_MAX);
					}
				}
				SetPWM2(pan.M_N_MAX);
				if (pan.Run_I_C >= pan.I_C) //运行到目标速度
				{
					pan.acc = 0;
				}
			}
		}
		else if (pan.dec)
		{
			pan.C_inter_T++;
			if (pan.C_inter_T >= pan.T_inter_T) //更新下一个速度
			{
				pan.C_inter_T = 0;
				if (pan.Run_I_C > pan.I_C || pan.Run_I_C == 0) //未到指定速度
				{
					if (pan.Run_I_C)
						pan.Run_I_C--;
					
					if (pan.Run_I_C > 0) //防止除以0;
					{
						pan.T_inter_T = 20 * pan.Run_I_C / 100 + 1;
						pan.M_N_MAX = 4000000 / (20 * pan.Run_I_C);
						SetPWM2(pan.M_N_MAX);
						if (pan.lead) //主轴,引领副轴运动
						{
							if (dolly.set)
							{
								dolly.M_N_MAX = pan.M_N_MAX * pan.S / dolly.S;
								SetPWM(dolly.M_N_MAX);
							}
							if (titl.set)
							{
								titl.M_N_MAX = pan.M_N_MAX * pan.S / titl.S;
								SetPWM3(titl.M_N_MAX);
							}
							if (follow_focus_zoom.set)
							{
								follow_focus_zoom.M_N_MAX = pan.M_N_MAX * pan.S / follow_focus_zoom.S;
								SetPWM4(follow_focus_zoom.M_N_MAX);
							}
							if (tower.set)
							{
								tower.M_N_MAX = pan.M_N_MAX * pan.S / tower.S;
								SetPWM5(tower.M_N_MAX);
							}
						}
					}
					if (pan.Run_I_C == pan.I_C || pan.Run_I_C == 0) //减速到目标速度
					{
						pan.dec = 0;
						if (pan.I_C == 0) //目标速度为0则停止，并复位摇杆(为1时)
						{
							TIM_Cmd(TIM2, DISABLE);
							pan.ON = 0;
							pan.yg_on = 0;

							if (pan.lead)
							{
								pan.set = 0;
								pan.lead = 0;
								run_stucture.ON = 0;

								if (dolly.set)
								{
									dolly.set = 0;
									dolly.ON = 0;
									dolly.yg_on = 0;
									TIM_Cmd(TIM10, DISABLE);			//change by hwz 20230308
								}
								if (titl.set)
								{
									titl.set = 0;
									titl.ON = 0;
									titl.yg_on = 0;
									TIM_Cmd(TIM3, DISABLE);
								}
								if (follow_focus_zoom.set)
								{
									follow_focus_zoom.set = 0;
									follow_focus_zoom.ON = 0;
									follow_focus_zoom.yg_on = 0;
									TIM_Cmd(TIM4, DISABLE);
								}
								if (tower.set)
								{
									tower.set = 0;
									tower.ON = 0;
									tower.yg_on = 0;
									TIM_Cmd(TIM5, DISABLE);
								}
							}
							Record_data.pan = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
						}
					}
				}
			}
		}
	}
}

// TITL轴
void TIM3_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM3, TIM_IT_Update) == SET) //溢出中断
	{
		if (titl.dir)
			titl.position++;
		else
			titl.position--;

		TIM_ClearITPendingBit(TIM3, TIM_IT_Update); //清除中断标志位

		if (titl.lead)
		{
			if (titl.position == titl.p_DRC) //到达减速位置,开始减速
			{
				if (run_stucture.synchronous_run.run_no_stop == 1)
				{
					run_stucture.synchronous_run.point_switch = 1;
				}
				else
				{
					titl.dec = 1;
					titl.I_C = 1; // 0则停止，1则运行到位置再停止
				}
			}
		}
		if (titl.set)
		{
			if (titl.position == titl.go_p && run_stucture.stop_and_run == 0) //到达目标位置停止
			{
				titl.acc = 0;
				titl.dec = 1;
				titl.I_C = 0;

				// 自复位电位器控制变焦
				Follow_Focus_Synchronous_Movement_Over();
		
				// 大疆稳定器同步运动结束
				Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
				DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
				DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位

				if ( run_stucture.run_auto )
				{
					run_stucture.ON = 0;
					if (run_stucture.go_p1_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 1;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p2_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 1;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p3_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 1;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p4_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 1;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_left_flag)
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 1;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_right_flag)
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 1;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					run_stucture.go_left_flag = 0;
					run_stucture.go_right_flag = 0;
					run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				}
			}
		}
		///////////////////////////////////////////
		if (titl.acc) //加速
		{
			titl.C_inter_T++;					  //中断计数
			if (titl.C_inter_T >= titl.T_inter_T) //达到10ms的中断次数则增加速度
			{
				titl.C_inter_T = 0;							  //计数清零
				titl.Run_I_C++;								  //当前速度计数
				titl.T_inter_T = 20 * titl.Run_I_C / 100 + 1; //更新下次中断计数
				titl.M_N_MAX = 4000000 / (20 * titl.Run_I_C); //重装载值计算
				if (titl.lead)								  //主轴
				{
					if (dolly.set)
					{
						dolly.M_N_MAX = titl.M_N_MAX * titl.S / dolly.S;
						SetPWM(dolly.M_N_MAX);
					}
					if (pan.set)
					{
						pan.M_N_MAX = titl.M_N_MAX * titl.S / pan.S;
						SetPWM2(pan.M_N_MAX);
					}
					if (follow_focus_zoom.set)
					{
						follow_focus_zoom.M_N_MAX = titl.M_N_MAX * titl.S / follow_focus_zoom.S;
						SetPWM4(follow_focus_zoom.M_N_MAX);
					}
					if (tower.set)
					{
						tower.M_N_MAX = titl.M_N_MAX * titl.S / tower.S;
						SetPWM5(tower.M_N_MAX);
					}
				}
				SetPWM3(titl.M_N_MAX);
				if (titl.Run_I_C >= titl.I_C) //运行到目标速度
				{
					titl.acc = 0;
				}
			}
		}
		else if (titl.dec)
		{
			titl.C_inter_T++;
			if (titl.C_inter_T >= titl.T_inter_T) //更新下一个速度
			{
				titl.C_inter_T = 0;
				if (titl.Run_I_C > titl.I_C || titl.Run_I_C == 0) //未到指定速度
				{
					if (titl.Run_I_C){
						titl.Run_I_C--;
					}
					
					if (titl.Run_I_C > 0) //防止除以0;
					{
						titl.T_inter_T = 20 * titl.Run_I_C / 100 + 1;
						titl.M_N_MAX = 4000000 / (20 * titl.Run_I_C);
						SetPWM3(titl.M_N_MAX);
						if (titl.lead) //主轴,引领副轴运动
						{
							if (dolly.set)
							{
								dolly.M_N_MAX = titl.M_N_MAX * titl.S / dolly.S;
								SetPWM(dolly.M_N_MAX);
							}
							if (pan.set)
							{
								pan.M_N_MAX = titl.M_N_MAX * titl.S / pan.S;
								SetPWM2(titl.M_N_MAX);
							}
							if (follow_focus_zoom.set)
							{
								follow_focus_zoom.M_N_MAX = titl.M_N_MAX * titl.S / follow_focus_zoom.S;
								SetPWM4(follow_focus_zoom.M_N_MAX);
							}
							if (tower.set)
							{
								tower.M_N_MAX = titl.M_N_MAX * titl.S / tower.S;
								SetPWM5(tower.M_N_MAX);
							}
						}
					}
					if (titl.Run_I_C == titl.I_C || titl.Run_I_C == 0) //减速到目标速度
					{
						titl.dec = 0;
						if (titl.I_C == 0) //目标速度为0则停止，并复位摇杆
						{
							TIM_Cmd(TIM3, DISABLE);
							titl.ON = 0;
							titl.yg_on = 0;

							if (titl.lead)
							{
								run_stucture.ON = 0;
								titl.set = 0;
								titl.lead = 0;

								if (dolly.set)
								{
									dolly.set = 0;
									dolly.ON = 0;
									dolly.yg_on = 0;
									TIM_Cmd(TIM10, DISABLE);			//change by hwz 
								}
								if (pan.set)
								{
									pan.set = 0;
									pan.ON = 0;
									pan.yg_on = 0;
									TIM_Cmd(TIM2, DISABLE);
								}
								if (follow_focus_zoom.set)
								{
									follow_focus_zoom.set = 0;
									follow_focus_zoom.ON = 0;
									follow_focus_zoom.yg_on = 0;
									TIM_Cmd(TIM4, DISABLE);
								}
								if (tower.set)
								{
									tower.set = 0;
									tower.ON = 0;
									tower.yg_on = 0;
									TIM_Cmd(TIM5, DISABLE);
								}
							}
							Record_data.titl = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
						}
					}
				}
			}
		}
	}
}
// FOLLOW_FOCUS_ZOOM轴
void TIM4_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET) //溢出中断
	{
		TIM_ClearITPendingBit(TIM4, TIM_IT_Update); //清除中断标志位
		
		if( follow_focus_zoom.yg_on == 1 && limit_point_follow_focus_zoom.limit_point_A_set == 1 && limit_point_follow_focus_zoom.limit_point_B_set == 1 )
		{
			if( follow_focus_zoom.dir ){
				if( follow_focus_zoom.position >= limit_point_follow_focus_zoom.limit_point_left )
				{
					limit_point_follow_focus_zoom.limit_direction = 1;
					limit_point_follow_focus_zoom.M_N_MAX = follow_focus_zoom.M_N_MAX;
					follow_focus_zoom.dec = 0;
					TIM_Cmd(TIM4, DISABLE);
					follow_focus_zoom.ON = 0;
					follow_focus_zoom.yg_on = 0;
					Record_data.follow_focus.zoom = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
					if (follow_focus_zoom.lead)
					{
						run_stucture.ON = 0;
						follow_focus_zoom.set = 0;
						follow_focus_zoom.lead = 0;

						if (dolly.set)
						{
							dolly.set = 0;
							dolly.ON = 0;
							dolly.yg_on = 0;
							TIM_Cmd(TIM10, DISABLE);		//change by hwz 20230308
						}
						if (pan.set)
						{
							pan.set = 0;
							pan.ON = 0;
							pan.yg_on = 0;
							TIM_Cmd(TIM2, DISABLE);
						}
						if (titl.set)
						{
							titl.set = 0;
							titl.ON = 0;
							titl.yg_on = 0;
							TIM_Cmd(TIM3, DISABLE);
						}
						if (tower.set)
						{
							tower.set = 0;
							tower.ON = 0;
							tower.yg_on = 0;
							TIM_Cmd(TIM5, DISABLE);
						}
					}
					return;
				}
			}
			else{
				if( follow_focus_zoom.position <= limit_point_follow_focus_zoom.limit_point_right )
				{
					limit_point_follow_focus_zoom.limit_direction = 2;
					limit_point_follow_focus_zoom.M_N_MAX = follow_focus_zoom.M_N_MAX;
					follow_focus_zoom.dec = 0;
					TIM_Cmd(TIM4, DISABLE);
					follow_focus_zoom.ON = 0;
					follow_focus_zoom.yg_on = 0;
					Record_data.follow_focus.zoom = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
					if (follow_focus_zoom.lead)
					{
						run_stucture.ON = 0;
						follow_focus_zoom.set = 0;
						follow_focus_zoom.lead = 0;

						if (dolly.set)
						{
							dolly.set = 0;
							dolly.ON = 0;
							dolly.yg_on = 0;
							TIM_Cmd(TIM10, DISABLE);			//change by hwz 20230308
						}
						if (pan.set)
						{
							pan.set = 0;
							pan.ON = 0;
							pan.yg_on = 0;
							TIM_Cmd(TIM2, DISABLE);
						}
						if (titl.set)
						{
							titl.set = 0;
							titl.ON = 0;
							titl.yg_on = 0;
							TIM_Cmd(TIM3, DISABLE);
						}
						if (tower.set)
						{
							tower.set = 0;
							tower.ON = 0;
							tower.yg_on = 0;
							TIM_Cmd(TIM5, DISABLE);
						}
					}
					return;
				}
			}
		}
		
		if (follow_focus_zoom.dir)
		{
			follow_focus_zoom.position++;
		}
		else
		{
			follow_focus_zoom.position--;
		}
		
		if (follow_focus_zoom.lead)
		{
			if (follow_focus_zoom.position == follow_focus_zoom.p_DRC) //到达减速位置,开始减速
			{
				if (run_stucture.synchronous_run.run_no_stop == 1)
				{
					run_stucture.synchronous_run.point_switch = 1;
				}
				else
				{
					follow_focus_zoom.dec = 1;
					follow_focus_zoom.I_C = 1; // 0则停止，1则运行到位置再停止
				}
			}
		}
		if (follow_focus_zoom.set)
		{
			if (follow_focus_zoom.position == follow_focus_zoom.go_p && run_stucture.stop_and_run == 0) //到达目标位置停止
			{
				follow_focus_zoom.acc = 0;
				follow_focus_zoom.dec = 1;
				follow_focus_zoom.I_C = 0;

				// 自复位电位器控制变焦
				Follow_Focus_Synchronous_Movement_Over();
				
				// 大疆稳定器同步运动结束
				Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
				DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
				DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位

				if ( run_stucture.run_auto )
				{
					run_stucture.ON = 0;
					if (run_stucture.go_p1_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 1;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p2_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 1;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p3_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 1;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_p4_flag) //发送位置到遥控器
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 1;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_left_flag)
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 1;
						run_stucture.At_PRIGHT = 0;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					else if (run_stucture.go_right_flag)
					{
						run_stucture.At_PA = 0;
						run_stucture.At_PB = 0;
						run_stucture.At_PC = 0;
						run_stucture.At_PD = 0;
						run_stucture.At_PLEFT = 0;
						run_stucture.At_PRIGHT = 1;
						if (run_stucture.run_auto)
						{
							run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
							run_stucture.i_auto_start = 0;
						}
					}
					run_stucture.go_left_flag = 0;
					run_stucture.go_right_flag = 0;
					run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				}
			}
		}
		///////////////////////////////////////////
		if (follow_focus_zoom.acc) //加速
		{
			follow_focus_zoom.C_inter_T++;									//中断计数
			if (follow_focus_zoom.C_inter_T >= follow_focus_zoom.T_inter_T) //达到10ms的中断次数则增加速度
			{
				follow_focus_zoom.C_inter_T = 0;										//计数清零
				follow_focus_zoom.Run_I_C++;											//当前速度计数
				follow_focus_zoom.T_inter_T = 20 * follow_focus_zoom.Run_I_C / 100 + 1; //更新下次中断计数
				follow_focus_zoom.M_N_MAX = 4000000 / (20 * follow_focus_zoom.Run_I_C); //重装载值计算
				if (follow_focus_zoom.lead)												//主轴
				{
					if (dolly.set)
					{
						dolly.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / dolly.S;
						SetPWM(dolly.M_N_MAX);
					}
					if (pan.set)
					{
						pan.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / pan.S;
						SetPWM2(pan.M_N_MAX);
					}
					if (titl.set)
					{
						titl.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / titl.S;
						SetPWM3(titl.M_N_MAX);
					}
					if (tower.set)
					{
						tower.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / tower.S;
						SetPWM5(tower.M_N_MAX);
					}
				}
				SetPWM4(follow_focus_zoom.M_N_MAX);
				if (follow_focus_zoom.Run_I_C >= follow_focus_zoom.I_C) //运行到目标速度
				{
					follow_focus_zoom.acc = 0;
				}
			}
		}
		else if (follow_focus_zoom.dec)
		{
			follow_focus_zoom.C_inter_T++;
			if (follow_focus_zoom.C_inter_T >= follow_focus_zoom.T_inter_T) //更新下一个速度
			{
				follow_focus_zoom.C_inter_T = 0;
				if (follow_focus_zoom.Run_I_C > follow_focus_zoom.I_C || follow_focus_zoom.Run_I_C == 0) //未到指定速度
				{
					if (follow_focus_zoom.Run_I_C){
						follow_focus_zoom.Run_I_C--;
					}

					if (follow_focus_zoom.Run_I_C > 0) //防止除以0;
					{
						follow_focus_zoom.T_inter_T = 20 * follow_focus_zoom.Run_I_C / 100 + 1;
						follow_focus_zoom.M_N_MAX = 4000000 / (20 * follow_focus_zoom.Run_I_C);
						SetPWM4(follow_focus_zoom.M_N_MAX);
						if (follow_focus_zoom.lead) //主轴,引领副轴运动
						{
							if (dolly.set)
							{
								dolly.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / dolly.S;
								SetPWM(dolly.M_N_MAX);
							}
							if (pan.set)
							{
								pan.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / pan.S;
								SetPWM2(follow_focus_zoom.M_N_MAX);
							}
							if (titl.set)
							{
								titl.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / titl.S;
								SetPWM3(titl.M_N_MAX);
							}
							if (tower.set)
							{
								tower.M_N_MAX = follow_focus_zoom.M_N_MAX * follow_focus_zoom.S / tower.S;
								SetPWM5(tower.M_N_MAX);
							}
						}
					}
					if (follow_focus_zoom.Run_I_C == follow_focus_zoom.I_C || follow_focus_zoom.Run_I_C == 0) //减速到目标速度
					{
						follow_focus_zoom.dec = 0;
						if (follow_focus_zoom.I_C == 0) //目标速度为0则停止，并复位摇杆
						{
							TIM_Cmd(TIM4, DISABLE);
							follow_focus_zoom.ON = 0;
							follow_focus_zoom.yg_on = 0;
							Record_data.follow_focus.zoom = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
							
							if (follow_focus_zoom.lead)
							{
								run_stucture.ON = 0;
								follow_focus_zoom.set = 0;
								follow_focus_zoom.lead = 0;

								if (dolly.set)
								{
									dolly.set = 0;
									dolly.ON = 0;
									dolly.yg_on = 0;
									TIM_Cmd(TIM10, DISABLE);			//change by hwz 20230308								}
								if (pan.set)
								{
									pan.set = 0;
									pan.ON = 0;
									pan.yg_on = 0;
									TIM_Cmd(TIM2, DISABLE);
								}
								if (titl.set)
								{
									titl.set = 0;
									titl.ON = 0;
									titl.yg_on = 0;
									TIM_Cmd(TIM3, DISABLE);
								}
								if (tower.set)
								{
									tower.set = 0;
									tower.ON = 0;
									tower.yg_on = 0;
									TIM_Cmd(TIM5, DISABLE);
								}
							}
						}
					}
				}
			}
		}
	}
}
	}
// TOWER轴 不参与同步
void TIM5_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM5, TIM_IT_Update) == SET) //溢出中断
	{
		if (tower.dir)
			tower.position++;
		else
			tower.position--;

		TIM_ClearITPendingBit(TIM5, TIM_IT_Update); //清除中断标志位
		if (tower.set || tower.yg_on)
		{
			if (tower.lead)
			{
				if (tower.position == tower.p_DRC) //到达减速位置,开始减速
				{
					tower.dec = 1;
					tower.I_C = 1; // 0则停止，1则运行到位置再停止
				}
			}
			if (tower.set)
			{
				if (tower.position == tower.go_p) //到达目标位置停止
				{
					tower.acc = 0;
					tower.dec = 0;
					tower.Run_I_C = 0;
					TIM_Cmd(TIM5, DISABLE);
					tower.ON = 0;
					tower.lead = 0;
					tower.set = 0;
					if (!((titl.set && titl.position != titl.go_p) || (pan.set && pan.position != pan.go_p) || (dolly.set && dolly.position != dolly.go_p)))
					{
						run_stucture.ON = 0;
						run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
					}
				}
			}

			///////////////////////////////////////////
			if (tower.acc) //加速
			{
				tower.C_inter_T++;						//中断计数
				if (tower.C_inter_T >= tower.T_inter_T) //达到10ms的中断次数则增加速度
				{
					tower.C_inter_T = 0;							//计数清零
					tower.Run_I_C++;								//当前速度计数
					tower.T_inter_T = 20 * tower.Run_I_C / 100 + 1; //更新下次中断计数
					tower.M_N_MAX = 4000000 / (20 * tower.Run_I_C); //重装载值计算
					if (tower.lead)									//主轴
					{
						if (dolly.set)
						{
							dolly.M_N_MAX = tower.M_N_MAX * tower.S / dolly.S;
							SetPWM5(dolly.M_N_MAX);
						}
						if (pan.set)
						{
							pan.M_N_MAX = tower.M_N_MAX * tower.S / pan.S;
							SetPWM2(pan.M_N_MAX);
						}
						if (titl.set)
						{
							titl.M_N_MAX = tower.M_N_MAX * tower.S / titl.S;
							SetPWM3(titl.M_N_MAX);
						}
					}
					SetPWM5(tower.M_N_MAX);
					if (tower.Run_I_C >= tower.I_C) //运行到目标速度
					{

						tower.acc = 0;
					}
				}
			}
			else if (tower.dec)
			{
				tower.C_inter_T++;
				if (tower.C_inter_T >= tower.T_inter_T) //更新下一个速度
				{
					tower.C_inter_T = 0;
					if (tower.Run_I_C > tower.I_C) //未到指定速度
					{
						tower.Run_I_C--;
						if (tower.Run_I_C > 0) //防止除以0;
						{
							tower.T_inter_T = 20 * tower.Run_I_C / 100 + 1;
							tower.M_N_MAX = 4000000 / (20 * tower.Run_I_C);
							SetPWM5(tower.M_N_MAX);
						}
						if (tower.Run_I_C == tower.I_C) //减速到目标速度
						{
							tower.dec = 0;
							if (tower.I_C == 0) //目标速度为0则停止，并复位摇杆
							{
								TIM_Cmd(TIM5, DISABLE);
								tower.ON = 0;
								tower.yg_on = 0;
								Record_data.tower = 127;		   //复位摇杆，当摇杆反向时可以更新摇杆操作
								if (run_stucture.ON && tower.lead) //减速停止再去另一个点（运行过程中切换运行到其它点）
								{
									run_stucture.ON = 0;
									if (run_stucture.go_p1_flag)
									{
										Go_Point(dolly.p1,pan.p1,titl.p1,tower.p1);
									}
									else if (run_stucture.go_p2_flag)
									{

										Go_Point(dolly.p1,pan.p1,titl.p1,tower.p1);
									}
									else if (run_stucture.go_p3_flag)
									{
										Go_Point(dolly.p1,pan.p1,titl.p1,tower.p1);
									}
									else if (run_stucture.go_p4_flag)
									{
										Go_Point(dolly.p1,pan.p1,titl.p1,tower.p1);
									}
								}
							}
						}
					}
					else
					{
					}
				}
			}
		}
	}
}

void SetPWM(u32 arr) //设置频率
{
//    if(arr>50000)
//    {
//        if(arr>200000)
//            arr=200000;
//        TIM_PrescalerConfig(TIM9, 83, TIM_PSCReloadMode_Update);
//        TIM9->ARR=arr/4-1;
//    }
//    else
//    {
//        TIM_PrescalerConfig(TIM9, 20, TIM_PSCReloadMode_Update);
//        TIM9->ARR=arr-1;//周期
//        if(arr<700)
//        {
//            arr=arr;
//        }
//    }

	if (arr > 50000)
	{
		if (arr > 200000)
			arr = 200000;
		TIM_PrescalerConfig(TIM10, 83, TIM_PSCReloadMode_Update);
		TIM10->ARR = arr / 4 - 1;
	}
	else
	{
		TIM_PrescalerConfig(TIM10, 20, TIM_PSCReloadMode_Update);
		TIM10->ARR = arr - 1; //周期
		if (arr < 700)
		{
			arr = arr;
		}
	}
	
}

void SetPWM2(u32 arr) //设置频率
{
	if (arr > 50000)
	{
		if (arr > 400000)
		{
			if (arr > 1200000)
				arr = 1200000;
			TIM_PrescalerConfig(TIM2, 335, TIM_PSCReloadMode_Update);
			TIM2->ARR = arr / 35 - 1;
		}
		else
		{
			TIM_PrescalerConfig(TIM2, 83, TIM_PSCReloadMode_Update);
			TIM2->ARR = arr / 8 - 1;
		}
	}
	else
	{
		TIM_PrescalerConfig(TIM2, 20, TIM_PSCReloadMode_Update);
		TIM2->ARR = arr / 2 - 1; //周期
	}
}

void SetPWM3(u32 arr) //设置频率
{
	if (arr > 50000)
	{
		if (arr > 400000)
		{
			if (arr > 1200000)
				arr = 1200000;
			TIM_PrescalerConfig(TIM3, 335, TIM_PSCReloadMode_Update);
			TIM3->ARR = arr / 35 - 1;
		}
		else
		{
			TIM_PrescalerConfig(TIM3, 83, TIM_PSCReloadMode_Update);
			TIM3->ARR = arr / 8 - 1;
		}
	}
	else
	{
		TIM_PrescalerConfig(TIM3, 20, TIM_PSCReloadMode_Update);
		TIM3->ARR = arr / 2 - 1; //周期
	}
}

void SetPWM5(u32 arr) //设置频率
{
	if (arr > 50000)
	{
		if (arr > 400000)
		{
			if (arr > 1200000)
				arr = 1200000;
			TIM_PrescalerConfig(TIM5, 335, TIM_PSCReloadMode_Update);
			TIM5->ARR = arr / 35 - 1;
		}
		else
		{
			TIM_PrescalerConfig(TIM5, 83, TIM_PSCReloadMode_Update);
			TIM5->ARR = arr / 8 - 1;
		}
	}
	else
	{
		TIM_PrescalerConfig(TIM5, 20, TIM_PSCReloadMode_Update);
		TIM5->ARR = arr / 2 - 1; //周期
	}
}

void SetPWM4(u32 arr) //设置频率
{
	if (arr > 50000)
	{
		if (arr > 400000)
		{
			if (arr > 1200000)
				arr = 1200000;
			TIM_PrescalerConfig(TIM4, 335, TIM_PSCReloadMode_Update);
			TIM4->ARR = arr / 35 - 1;
		}
		else
		{
			TIM_PrescalerConfig(TIM4, 83, TIM_PSCReloadMode_Update);
			TIM4->ARR = arr / 8 - 1;
		}
	}
	else
	{
		TIM_PrescalerConfig(TIM4, 20, TIM_PSCReloadMode_Update);
		TIM4->ARR = arr / 2 - 1; //周期
	}
}

//计算C_S_remain距离下的最大，加减速次数
u16 Check_J_MAX(u32 C_S_remain, u16 C_J_NOW)
{
	u16 C_J_MAX;																			   //		S_drc=x^2/10+x+1;//利于计算使用的公式
	C_J_MAX = (sqrt(100 + 20 * (C_S_remain + C_J_NOW * C_J_NOW / 10 + C_J_NOW - 1)) - 10) / 2; // S_remain=(x^2/10+x+1)*2-(x2^2/10+x2+1)转化而得
	return C_J_MAX;
}
u16 Check_J_MAX2(u32 C_S_remain)
{
	u16 C_J_MAX; //		S_drc=x^2/10+x+1;//利于计算使用的公式
	if (C_S_remain > 10)
		C_J_MAX = (sqrt(15 + 10 * C_S_remain) - 5); // S_remain=(x^2/10+x+1)*2-(x2^2/10+x2+1)转化而得
	else
		C_J_MAX = 0;
	return C_J_MAX;
}

void timer_handle()
{
	if (timer._10ms <= 2) // 50 ms定时计数
	{
		timer._10ms++;
	}		
	if (timer._40ms <= 40) // 50 ms定时计数
	{
		timer._40ms++;
	}	
	if (timer._50ms <= 50) // 50 ms定时计数
	{
		timer._50ms++;
	}
	if (timer._100ms <= 100) // 100 ms定时计数
	{
		timer._100ms++;
	}
	if (timer._200ms <= 200) // 200 ms定时计数
	{
		timer._200ms++;
	}
	if (timer._500ms <= 500) // 200 ms定时计数
	{
		timer._500ms++;
	}
	
	lora_reg.tick++;
}

// 速度-幅度映射函数
int get_step_size(int speed) {
    if (speed == 15) return 300;
		else if (speed >= 13) return 280;
		else if (speed >= 11) return 250;
		else if (speed >= 9) return 220;
		else if (speed >= 7) return 200;
		else if (speed >= 5) return 150;
		else if (speed >= 3) return 100;
    else if (speed >= 1) return 50;
    else return 0;
}
u8 focus_auto_flag=0;
u8 DJI_zoom_record_data_changege = 0;
int  DJI_zoom_auto_data=0,focus_auto_data=0;	
unsigned short current_zoom=127; 
extern u8   zoom_focus_speed;
static int target_zoom =0; //0x7F<<4; // 初始化为默认值127
extern int DJI_zoom_record_data;
uint8_t sending_complete = 0;
void timer_event_handle()
{
	if (timer._10ms >= 2)
	{
		timer._10ms = 0;

//		MAX_V_calculation();
		
					// 静态变量：发送次数计数器和发送完成标志

					static uint16_t send_count = 0;
					// 只有当发送未完成时才执行
					if (!sending_complete) {

							TIM_Cmd(TIM10, DISABLE);		
														
							send_count++;		// 增加发送计数
								
								// 出现遥控器先连接摄像控制器，再开车体，车体会动起来
							if (send_count >= 800) {
										sending_complete = 1; // 标记发送完成
								}
						}
					else
					{
						MAX_V_calculation();
					}		
		
	}	
	if (timer._40ms >= 40)
	{
			timer._40ms = 0;	
			if(run_stucture.run_auto == 1)
			{
				if (lora_data_rx.key.syn_flag != last_syn_flag) {
						// 只要发生变化就执行
						run_stucture.run_auto = 0;
						dolly.dec = 1;
						dolly.I_C = 0; // 0则停止，1则运行到位置再停止	
//						lora_data_tx.key.run_auto=0;	
						lora_data_tx.decode.is_on_running=0;					
						// 更新上一次的状态
						last_syn_flag = lora_data_rx.key.syn_flag;
				}			
			}
			Set_zoom_cntl_focus_speed();
			current_zoom = lora_data_rx.ad_val.zoom;
			
			if (current_zoom < 110 || current_zoom > 140) {
				int step = get_step_size(zoom_focus_speed);						
				// 设置目标值（基于摇杆输入）
				if (current_zoom < 110) {
						target_zoom += step; // 向左（减小）
						DJI_zoom_auto_data = target_zoom;								
				} 
				else if (current_zoom > 140) {
						target_zoom -= step; // 向右（增加）
						DJI_zoom_auto_data = target_zoom;
				}
				
				// 确保最终值在范围内
				DJI_zoom_auto_data = (DJI_zoom_auto_data < 0) ? 0 : 
														 (DJI_zoom_auto_data > 4090) ? 4090 : DJI_zoom_auto_data;


				if(run_stucture.run_auto &&lora_data_rx.key.syn_flag == 1)
				{
					DJI_zoom_record_data=DJI_zoom_auto_data;
						Camera_Stabilizer_Follow_Focus_Motor_Control(0x01,0x00,0x02,(int)(DJI_zoom_auto_data));					
				}					
			}		
	}
	
	if (timer._50ms >= 50)
	{
		timer._50ms = 0;
		led_display_handle();	
		 if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11) == 0)
			{
					dog_dog = 1; // 高电平
			}
			else dog_dog = 0;
		 if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_1) == 0)
			{
					dog_dog2 = 1; // 高电平
			}
			else dog_dog2 = 0;	
			
	}
	if (timer._100ms >= 100)
	{
		timer._100ms = 0;
		if((lora_data_rx.ad_val.dolly<=50 ||lora_data_rx.ad_val.dolly>=200) && sending_complete==1)
		{
			TIM_Cmd(TIM10, ENABLE);	
		}
		
	}
	if (timer._200ms >= 200)
	{
		timer._200ms = 0;
		check_dip_switch_fre();
		// Chcek_switch_Fre();
//		lora_data_tx.car_camera_state=0x02;
		
		if(AutoLimit.chuange_motor_speed_flag==0)
		{
				powertmp=Get_Adc_Average();
				//if(AutoLimit.old_Power_V !=powertmp)
				{
					if(powertmp < 2000)		//使用电池
					{
				//		motor_set_speed1();
					}
					else								//使用外部24V供电
					{
				//		motor_set_speed2();
					}
				}

		}
	
	}
	if (timer._500ms >= 500)
	{
		timer._500ms=0;
				lora_data_tx.car_camera_state=0x02;
		last_syn_flag =lora_data_rx.key.syn_flag;
		motor_get_all_param();
		dog_flag=1;
		if(DJI_SDK_DATA.follow_focus_calibration_status ==0 && set_point_done ==0 )
		{
			Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);

		}
	}
	lora_address_change_handle();
}
