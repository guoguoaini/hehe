#include "stepper_motor.h"

/**
 * 初始化步进电机方向引脚
 *
**/
void Motor_Direction_Init()
{
	//方向PA5
	GPIO_InitTypeDef  GPIO_InitStructure;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);  

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_ResetBits(GPIOA,GPIO_Pin_5);
}

/**
 * 设置步进电机方向
 *
**/
void Motor_Set_Direction(uint8_t dir)
{
	if(dir == 1)
	{
		// PA5置高电平（对应一种方向，如电机正转）
		GPIO_SetBits(GPIOA, GPIO_Pin_5);
	}
	else
	{
		// PA5置低电平（对应另一种方向，如电机反转）
		GPIO_ResetBits(GPIOA, GPIO_Pin_5);
	}
}


void Stepper_Motor_Stop(void)
{
    // 方式1：禁用TIM4计数器（整体关闭定时器，最简洁高效）
    TIM_Cmd(TIM4, DISABLE);

    // 可选方式2：仅禁用TIM4_CH3通道输出（不关闭定时器，仅切断当前通道PWM）
    // TIM_CCxCmd(TIM4, TIM_Channel_3, TIM_CCx_Disable);
    
}

void Stepper_Motor_Start(void)
{
    // 方式1：禁用TIM4计数器（整体关闭定时器，最简洁高效）
    TIM_Cmd(TIM4, ENABLE);

    // 可选方式2：仅禁用TIM4_CH3通道输出（不关闭定时器，仅切断当前通道PWM）
//	TIM_CCxCmd(TIM4, TIM_Channel_3, TIM_CCx_Enable);
   
}




/* CH3的占空比配置值 */
//uint16_t CCR3_Val = 4200;  //20KHz 50%占空比
uint16_t CCR3_Val = 2800;    // 15KHz  50%占空比
//uint16_t CCR3_Val = 2100;  // 10KHz  50%占空比
uint16_t TIM4_ARR_Value = 5599; // 自动重装值（15KHz对应，全局可访问）
uint16_t PrescalerValue ; //预分频系数

/**
  * @brief  配置TIM4_CH3通道 PB8的脉冲频率和占空比
  *         1.APB1 Timer clocks 是84MHz
  *         2.PB8 对于TIM4_CH3 (OC3)
  *         3.频率公式:84MHz / [(0+1) * (4199+1)] = 84MHz / 4200 = 20KHz
  * @param   
  * @retval 
  * @note   
  *         
  */
void TIM_Config()
{
	GPIO_InitTypeDef         GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef        TIM_OCInitStructure;

	/* TIM4 clock enable */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

	/* GPIOC clock enable */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

	/* GPIOC Configuration:  TIM4 CH3 (PB8) */
	GPIO_InitStructure.GPIO_Pin =  GPIO_Pin_8 ;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP ;
	GPIO_Init(GPIOB, &GPIO_InitStructure); 

	/* 配置PB8的复用映射为TIM4*/  
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_TIM4);
	
	/* Compute the prescaler value */
	PrescalerValue = 0;

	/* Time base configuration */
//	TIM_TimeBaseStructure.TIM_Period = 8399;                    //自动重装值（配合Prescaler=0，实现20KHz）
	TIM_TimeBaseStructure.TIM_Period = TIM4_ARR_Value;          //自动重装值（配合Prescaler=0，实现15KHz）
//	TIM_TimeBaseStructure.TIM_Period = 4199;                    //自动重装值（配合Prescaler=0，实现10KHz）
	TIM_TimeBaseStructure.TIM_Prescaler = PrescalerValue;       // 预分频值
	TIM_TimeBaseStructure.TIM_ClockDivision = 0;                // 时钟分割因子，无分割
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);             // 初始化TIM4

	/* PWM1 Mode configuration: Channel1 */
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;              // PWM模式1
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;  // 使能输出
	TIM_OCInitStructure.TIM_Pulse = CCR3_Val;                      // CH3的比较值（决定占空比）
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;      // 输出极性：高电平有效
	TIM_OC3Init(TIM4, &TIM_OCInitStructure);                      // 初始化TIM4_CH3
	
    /* 使能TIM4_CH3的预装载寄存器 */
	TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable); 

	/* 使能TIM4的自动重装预装载寄存器 */
	TIM_ARRPreloadConfig(TIM4, ENABLE);

	/* TIM4 enable counter */
//	TIM_Cmd(TIM4, ENABLE);  //初始化先不开启TIM4的使能
}


/**
  * @brief  PWM占空比设置函数（精准控制TIM4_CH3输出占空比）
  * @param  duty_ratio: 占空比百分比（0 ~ 100，代表0% ~ 100%）
  * @retval 无
  * @note   1. 调用前必须先执行TIM_Config()初始化PWM
  *         2. 基于15KHz PWM配置，自动计算对应CCR3值，无需手动换算
  */
void Motor_Set_PWM_Duty(int8_t duty_ratio)
{
	uint16_t new_ccr3_val;

	// 边界值保护：防止传入超出0~100的无效值
	if(duty_ratio > 100)
	{
		duty_ratio = 100; // 超出100则强制设为100%（满占空比）
	}
	else if(duty_ratio < 0)
	{
		duty_ratio = 0; // 低于0则强制设为0%（零占空比）
	}

	// 计算对应CCR3值：占空比 = CCR3 / (ARR + 1) → CCR3 = 占空比(小数) * (ARR + 1)
	new_ccr3_val = (uint16_t)(((uint32_t)duty_ratio * (TIM4_ARR_Value + 1)) / 100);

	// 更新TIM4_CH3的比较值（直接操作寄存器，实时生效）
	TIM_SetCompare3(TIM4, new_ccr3_val);

	// 更新全局CCR3_Val（保持变量与实际寄存器值一致）
	CCR3_Val = new_ccr3_val;
}

