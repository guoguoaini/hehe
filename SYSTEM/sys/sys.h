#ifndef __SYS_H
#define __SYS_H	 
#include "stm32f4xx.h" 
#include "utlis.h"

//////////////////////////////////////////////////////////////////////		
/*************************************************************************/
//心跳定时器
#define TIMER4_NVIC_IRQChannelPreemptionPriority			0
#define TIMER4_NVIC_IRQChannelSubPriority					1
#define TIMER12_NVIC_IRQChannelPreemptionPriority			0
#define TIMER12_NVIC_IRQChannelSubPriority					1

/********串口1为有线,串口4、串口6为无线,使用无线时串口4和串口6二选一********/
#define UART1_NVIC_IRQChannelPreemptionPriority				0
#define UART1_NVIC_IRQChannelSubPriority					2
#define UART1_DMA_TX_NVIC_IRQChannelPreemptionPriority		0
#define UART1_DMA_TX_NVIC_IRQChannelSubPriority				3

#define UART4_NVIC_IRQChannelPreemptionPriority				3
#define UART4_NVIC_IRQChannelSubPriority					0
#define UART4_DMA_TX_NVIC_IRQChannelPreemptionPriority		3
#define UART4_DMA_TX_NVIC_IRQChannelSubPriority				1

#define UART6_NVIC_IRQChannelPreemptionPriority				1
#define UART6_NVIC_IRQChannelSubPriority					0
#define UART6_DMA_TX_NVIC_IRQChannelPreemptionPriority		1
#define UART6_DMA_TX_NVIC_IRQChannelSubPriority				1
/*************************************************************************/
/*****使用球机后不会使用大疆稳定器、自制外置跟焦器************************/
//球机
#define UART5_NVIC_IRQChannelPreemptionPriority			1	// 抢占优先级
#define UART5_NVIC_IRQChannelSubPriority				2	// 子优先级
#define UART5_DMA_TX_NVIC_IRQChannelPreemptionPriority		1
#define UART5_DMA_TX_NVIC_IRQChannelSubPriority				3
/*************************************************************************/
//大疆稳定器can
#define CAN1_NVIC_IRQChannelPreemptionPriority			1
#define CAN1_NVIC_IRQChannelSubPriority					2
//定时器7,大疆跟焦器数据推送
#define TIMER7_NVIC_IRQChannelPreemptionPriority			1
#define TIMER7_NVIC_IRQChannelSubPriority					3

//直流无刷电机跟焦器
#define UART3_NVIC_IRQChannelPreemptionPriority				2
#define UART3_NVIC_IRQChannelSubPriority					0
#define UART3_DMA_TX_NVIC_IRQChannelPreemptionPriority		2
#define UART3_DMA_TX_NVIC_IRQChannelSubPriority				1
//步进电机跟焦器
#define FOLLOW_FOCUS_TIMER4_NVIC_IRQChannelPreemptionPriority		2
#define FOLLOW_FOCUS_TIMER4_NVIC_IRQChannelSubPriority				2
/*************************************************************************/

//编码器
#define EXTI_NVIC_IRQChannelPreemptionPriority	2
#define EXTI_NVIC_IRQChannelSubPriority			3

//dolly定时器
#define TIMER9_NVIC_IRQChannelPreemptionPriority			3
#define TIMER9_NVIC_IRQChannelSubPriority					0
#define TIMER10_NVIC_IRQChannelPreemptionPriority			3
#define TIMER10_NVIC_IRQChannelSubPriority					0
//pan定时器
#define TIMER2_NVIC_IRQChannelPreemptionPriority			3
#define TIMER2_NVIC_IRQChannelSubPriority					1
//titl定时器
#define TIMER3_NVIC_IRQChannelPreemptionPriority			3
#define TIMER3_NVIC_IRQChannelSubPriority					2
//tower定时器
#define TIMER5_NVIC_IRQChannelPreemptionPriority			3
#define TIMER5_NVIC_IRQChannelSubPriority					3
///////////////////////////////////////////////////////////////////////////

//0,不支持ucos
//1,支持ucos
#define SYSTEM_SUPPORT_OS		0		//定义系统文件夹是否支持UCOS
							
//位带操作,实现51类似的GPIO控制功能
//具体实现思想,参考<<CM3权威指南>>第五章(87页~92页).M4同M3类似,只是寄存器地址变了.
//IO口操作宏定义
#define BITBAND(addr, bitnum) ((addr & 0xF0000000)+0x2000000+((addr &0xFFFFF)<<5)+(bitnum<<2)) 
#define MEM_ADDR(addr)  *((volatile unsigned long  *)(addr)) 
#define BIT_ADDR(addr, bitnum)   MEM_ADDR(BITBAND(addr, bitnum)) 
//IO口地址映射
#define GPIOA_ODR_Addr    (GPIOA_BASE+20) //0x40020014
#define GPIOB_ODR_Addr    (GPIOB_BASE+20) //0x40020414 
#define GPIOC_ODR_Addr    (GPIOC_BASE+20) //0x40020814 
#define GPIOD_ODR_Addr    (GPIOD_BASE+20) //0x40020C14 
#define GPIOE_ODR_Addr    (GPIOE_BASE+20) //0x40021014 
#define GPIOF_ODR_Addr    (GPIOF_BASE+20) //0x40021414    
#define GPIOG_ODR_Addr    (GPIOG_BASE+20) //0x40021814   
#define GPIOH_ODR_Addr    (GPIOH_BASE+20) //0x40021C14    
#define GPIOI_ODR_Addr    (GPIOI_BASE+20) //0x40022014     

#define GPIOA_IDR_Addr    (GPIOA_BASE+16) //0x40020010 
#define GPIOB_IDR_Addr    (GPIOB_BASE+16) //0x40020410 
#define GPIOC_IDR_Addr    (GPIOC_BASE+16) //0x40020810 
#define GPIOD_IDR_Addr    (GPIOD_BASE+16) //0x40020C10 
#define GPIOE_IDR_Addr    (GPIOE_BASE+16) //0x40021010 
#define GPIOF_IDR_Addr    (GPIOF_BASE+16) //0x40021410 
#define GPIOG_IDR_Addr    (GPIOG_BASE+16) //0x40021810 
#define GPIOH_IDR_Addr    (GPIOH_BASE+16) //0x40021C10 
#define GPIOI_IDR_Addr    (GPIOI_BASE+16) //0x40022010 
 
//IO口操作,只对单一的IO口!
//确保n的值小于16!
#define PAout(n)   BIT_ADDR(GPIOA_ODR_Addr,n)  //输出 
#define PAin(n)    BIT_ADDR(GPIOA_IDR_Addr,n)  //输入 

#define PBout(n)   BIT_ADDR(GPIOB_ODR_Addr,n)  //输出 
#define PBin(n)    BIT_ADDR(GPIOB_IDR_Addr,n)  //输入 

#define PCout(n)   BIT_ADDR(GPIOC_ODR_Addr,n)  //输出 
#define PCin(n)    BIT_ADDR(GPIOC_IDR_Addr,n)  //输入 

#define PDout(n)   BIT_ADDR(GPIOD_ODR_Addr,n)  //输出 
#define PDin(n)    BIT_ADDR(GPIOD_IDR_Addr,n)  //输入 

#define PEout(n)   BIT_ADDR(GPIOE_ODR_Addr,n)  //输出 
#define PEin(n)    BIT_ADDR(GPIOE_IDR_Addr,n)  //输入

#define PFout(n)   BIT_ADDR(GPIOF_ODR_Addr,n)  //输出 
#define PFin(n)    BIT_ADDR(GPIOF_IDR_Addr,n)  //输入

#define PGout(n)   BIT_ADDR(GPIOG_ODR_Addr,n)  //输出 
#define PGin(n)    BIT_ADDR(GPIOG_IDR_Addr,n)  //输入

#define PHout(n)   BIT_ADDR(GPIOH_ODR_Addr,n)  //输出 
#define PHin(n)    BIT_ADDR(GPIOH_IDR_Addr,n)  //输入

#define PIout(n)   BIT_ADDR(GPIOI_ODR_Addr,n)  //输出 
#define PIin(n)    BIT_ADDR(GPIOI_IDR_Addr,n)  //输入

//以下为汇编函数
void WFI_SET(void);		//执行WFI指令
void INTX_DISABLE(void);//关闭所有中断
void INTX_ENABLE(void);	//开启所有中断
void MSR_MSP(u32 addr);	//设置堆栈地址 

void System_Reset(void);					//软件复位
#endif











