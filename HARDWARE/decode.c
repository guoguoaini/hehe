
#include "decode.h"

decode_data_struct decode;

/*************************************************************************/
//编码器 IO初始化
void Decode_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;

    RCC_AHB1PeriphClockCmd( RCC_AHB1Periph_GPIOC , ENABLE); 	//使能时钟
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;      						 		//对应引脚
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;                                 	//普通输入模式
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;                          	//100M
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;                                 	//上拉
    GPIO_Init(GPIOC, &GPIO_InitStructure);                                       	//初始化

//    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 ;       					//对应引脚
//    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;                                 	//普通输入模式
//    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;                           	//100M
//    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;                                 	//上拉
//    GPIO_Init(GPIOC, &GPIO_InitStructure);                                       	//初始化
	
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);         	//使能SYSCFG时钟
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOC, EXTI_PinSource5); 	//连接到中断线

    EXTI_InitStructure.EXTI_Line = EXTI_Line5;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling; //触发
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure); //根据EXTI_InitStruct中指定的参数初始化外设EXTI寄存器

    NVIC_InitStructure.NVIC_IRQChannel = EXTI9_5_IRQn;         //外部中断
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = EXTI_NVIC_IRQChannelPreemptionPriority; //抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = EXTI_NVIC_IRQChannelSubPriority;        //子优先级
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;              //使能外部中断通道
    NVIC_Init(&NVIC_InitStructure);   
	
//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);         //使能SYSCFG时钟
//    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOB, EXTI_PinSource12); //连接到中断线

//    EXTI_InitStructure.EXTI_Line = EXTI_Line12;
//    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
//    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising; //触发
//    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
//    EXTI_Init(&EXTI_InitStructure); //根据EXTI_InitStruct中指定的参数初始化外设EXTI寄存器

//    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;         //外部中断
//    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = EXTI_NVIC_IRQChannelPreemptionPriority; //抢占优先级
//    NVIC_InitStructure.NVIC_IRQChannelSubPriority = EXTI_NVIC_IRQChannelSubPriority;        //子优先级
//    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;              //使能外部中断通道
//    NVIC_Init(&NVIC_InitStructure);                              //配置
}
/*************************************************************************/

void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line5) != RESET) //判断某个线上的中断是否发生
    {
		if( EC1A )
		{
			decode.position++;
		}
		else
		{
			decode.position--;
		}
        EXTI_ClearITPendingBit(EXTI_Line5); //清除LINE上的中断标志位
    }
}

//void EXTI15_10_IRQHandler(void)
//{
//    if (EXTI_GetITStatus(EXTI_Line12) != RESET) //判断某个线上的中断是否发生
//    {
//        if (EC1A != EC1B) //正向
//        {
//			decode.position++;
//        }
//        else //反向
//        {
//			decode.position--;
//        }
//        EXTI_ClearITPendingBit(EXTI_Line12); //清除LINE上的中断标志位
//    }
//}
/*************************************************************************/

