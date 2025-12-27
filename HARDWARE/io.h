#ifndef __IO_H
#define __IO_H
#include "sys.h"

//#define CW_1 GPIO_ResetBits(GPIOA,GPIO_Pin_5)		//正向 dolly
//#define CW_0 GPIO_SetBits(GPIOA,GPIO_Pin_5)	//反向	 dolly
//#define CW2_1			GPIO_SetBits(GPIOA,GPIO_Pin_4)		//正向  pan
//#define CW2_0 		GPIO_ResetBits(GPIOA,GPIO_Pin_4)	//反向	pan
//#define CW3_1			GPIO_SetBits(GPIOA,GPIO_Pin_6)		//正向  titl
//#define CW3_0		 	GPIO_ResetBits(GPIOA,GPIO_Pin_6)	//反向	titl 
//#define CW5_1 		GPIO_SetBits(GPIOA,GPIO_Pin_1)		//正向  tower
//#define CW5_0 		GPIO_ResetBits(GPIOA,GPIO_Pin_1)	//反向  tower

#define CW_1 			GPIO_SetBits(GPIOA,GPIO_Pin_5)	//正向 dolly
#define CW_0 			GPIO_ResetBits(GPIOA,GPIO_Pin_5)	//反向	 dolly

#define CW2_1			GPIO_ResetBits(GPIOB,GPIO_Pin_5)		//正向  pan
#define CW2_0 		GPIO_SetBits(GPIOB,GPIO_Pin_5)	//反向	pan
#define CW3_1			GPIO_ResetBits(GPIOA,GPIO_Pin_6)		//正向  titl
#define CW3_0		  GPIO_SetBits(GPIOA,GPIO_Pin_6)	//反向	titl 
#define CW5_1 		//GPIO_ResetBits(GPIOA,GPIO_Pin_1)		//正向  tower
#define CW5_0 		//GPIO_SetBits(GPIOA,GPIO_Pin_1)	//反向  tower
#define CW4_1 		GPIO_ResetBits(GPIOB,GPIO_Pin_5)		//正向  follow_focus_zoom
#define CW4_0 		GPIO_SetBits(GPIOB,GPIO_Pin_5)	//反向  follow_focus_zoom

#define KEY 		GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_3)	//按键
#define LED_ON 		GPIO_SetBits(GPIOB,GPIO_Pin_4)	
#define LED_OFF 	GPIO_ResetBits(GPIOB,GPIO_Pin_4)//LED灯

#define KEY_compression		GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_3)	//Tower伸长
#define KEY_extension		GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_2)	//Tower缩短

//#define Brake_ON		GPIO_SetBits(GPIOC,GPIO_Pin_0)		//刹车
//#define Brake_OFF		GPIO_ResetBits(GPIOC,GPIO_Pin_0)		//刹车

#define Right_limit		GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_4)	//pan右限制
#define Left_Limit		GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_5)	//pan左限制

#if XT5
#define Read_Switch1	GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_14)	//PC14 拨码开关1号
#define Read_Switch2	GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_8)		//PC8 拨码开关2号	
#define Read_Switch3	GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_15)	//PA15 拨码开关3号
#endif

#if FM6
#define Read_Switch2	GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_14)	//拨码开关 频段
#define Read_Switch1	GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_8)	//拨码开关
#define Read_Switch3	GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_15)	//拨码开关	
#endif

#if DJI
#define Read_Switch1	GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_4)	//拨码开关 频段
#define Read_Switch2	GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_7)	//拨码开关
#define Read_Switch3	GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_5)	//拨码开关	
#endif

#define RS485_LED_ON 			GPIO_SetBits(GPIOB,GPIO_Pin_12)
#define RS485_LED_OFF		 	GPIO_ResetBits(GPIOB,GPIO_Pin_12)
#define RS485_LED_BLINK 	GPIO_ToggleBits(GPIOB,GPIO_Pin_12)
#define LORA_LED_ON 			GPIO_SetBits(GPIOB,GPIO_Pin_13)
#define LORA_LED_OFF 			GPIO_ResetBits(GPIOB,GPIO_Pin_13)
#define LORA_LED_BLINK 		GPIO_ToggleBits(GPIOB,GPIO_Pin_13)

extern u16 powertmp;

void Gpio_Init(void);
void Adc_Init(void);
u16 Get_Adc_Average(void);
#endif


