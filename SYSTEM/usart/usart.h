#ifndef __USART_H
#define __USART_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 
#include "lora.h"

#define USART_REC_LEN  			200  	//定义最大接收字节数 200
#define EN_USART1_RX 			1		//使能（1）/禁止（0）串口1接收
//	  	
//extern u8  USART_RX_BUF[USART_REC_LEN]; //接收缓冲,最大USART_REC_LEN个字节.末字节为换行符 
////如果想串口中断接收，请不要注释以下宏定义

void uart_init(u32 bound);

void 	DMA_tx(uint8_t *data,uint16_t size);
void 	DMA_Tx_Init(void);
void 	DMA_Rx_Init(void);
void 	RX_DataProcess(void);
void uart_init5(u32 bound);
void DMA_Rx5_Init(void);
void DMA_Tx5_Init(void);
void TX422(void);
u8 Rx_Check_Sums(u8 *Rx_Data,u8 size);

u8 Tx_Check_Sums(u8 *Tx_Data,u8 size);
void DMA_tx5(uint8_t *data,uint16_t size);
void DMA_chech_tx5(uint8_t *data,uint16_t size);

void UE155_YG_Control(void);
void UE155_video_Control(void);

u8 Check_YG_AD_chuange(u8 data,u8 Record_data);//云台摇杆值检测变化
u8 Check_v_AD_chuange(u8 data,u8 Record_data);//云台限速值检测变化
void KEY_Control(void);

void TX422_run_time(u8 time);//写入运行的时间
void	UE155_GO_POINT(void);//写入目标位置

void	UE155_Get_Information(void);//获取位置信息
void Record_Coordinates(void);//记录坐标

void	Check_position(void);//检测位置
void  Sent_Uart_Err(unsigned char err_dat,unsigned char temp,unsigned char temp1);
u8	compare_posiyion(void);//比较位置

extern u32	UE155_time2;
extern u16 i_RX;
extern u8 RX_on_flage;
extern unsigned char gAddr;

extern unsigned char Tx_Buf[64];
extern unsigned char Rx_Buf[64];
extern u8 RX_sec_time_on_flage;
extern u8 Left_min,Left_max,Right_min,Right_max;//摇杆节点
extern u8	Tx422_Buf[32];

#define RS_485_TX_EN	GPIO_SetBits(GPIOB, GPIO_Pin_15)
#define RS_485_RX_EN	GPIO_ResetBits(GPIOB, GPIO_Pin_15)

#define RS_485_TX_EN2	GPIO_SetBits(GPIOC, GPIO_Pin_15)
#define RS_485_RX_EN2	GPIO_ResetBits(GPIOC, GPIO_Pin_15)
void process_usart1_data(void);
#endif



