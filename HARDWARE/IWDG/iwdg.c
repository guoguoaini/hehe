#include "stm32f4xx.h"
#include "iwdg.h"

u8 WWDG_CNT=0X7F;

//prer：预分频值
//rlr：自动重装载值
void IWDG_Init(unsigned char prer,unsigned int rlr)//IWDG初始化
{
	IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);//取消写保护，方便后续调用寄存器
	IWDG_SetPrescaler(prer);//设置预分频值
	IWDG_SetReload(rlr);//设置重装载值
	IWDG_ReloadCounter();//把重装载寄存器rlr的值加载到KR寄存器中，进行看门狗喂狗
	IWDG_Enable();//看门狗使能
}
 
void IWDG_FEED(void)//看门狗喂狗
{
	IWDG_ReloadCounter();//往KR寄存器中写0xAAAA；
}

void WWDG_Init(u8 tr,u8 wr,u32 fprer)
{
 
	NVIC_InitTypeDef NVIC_InitStructure;
 
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_WWDG,ENABLE); //使能窗口看门狗时钟
	
	WWDG_CNT=tr&WWDG_CNT;   //初始化WWDG_CNT. 
	WWDG_SetPrescaler(fprer); //设置分频值
	WWDG_SetWindowValue(wr); //设置窗口值
//	WWDG_SetCounter(WWDG_CNT);//设置计数值
	WWDG_Enable(WWDG_CNT);  //开启看门狗
	
	NVIC_InitStructure.NVIC_IRQChannel=WWDG_IRQn;  //窗口看门狗中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x03;  //抢占优先级为2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x03;					//子优先级为3
	NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;  //使能窗口看门狗
	NVIC_Init(&NVIC_InitStructure);
	
	WWDG_ClearFlag();//清除提前唤醒中断标志位
  WWDG_EnableIT();//开启提前唤醒中断
}

//窗口看门狗中断服务程序 
void WWDG_IRQHandler(void)
{
	WWDG_SetCounter(WWDG_CNT); //重设窗口看门狗值
	WWDG_ClearFlag();//清除提前唤醒中断标志位
}
