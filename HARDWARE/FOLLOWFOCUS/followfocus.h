#ifndef __FOLLOWFOCUS_H
#define __FOLLOWFOCUS_H

#include "sys.h"
#include "delay.h"

#define FOLLOW_FOCUS_ENABLE	1	//直流无刷电机版
#define STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE	0	//步进电机版

#define MOTOR_RS485_TX_EN	GPIO_SetBits(GPIOB, GPIO_Pin_1)
#define MOTOR_RS485_RX_EN	GPIO_ResetBits(GPIOB, GPIO_Pin_1)

struct Focus_Motor_Control
{
	unsigned int tick;
	struct
	{
		unsigned int tick;
		unsigned char state;
	}command;
	
	struct
	{
		unsigned int tick;
		unsigned char state;
	}tx;
	
	unsigned int follow_focus_tick;
	unsigned char follow_focus_calibration_state;		//是否校准		
	unsigned char FollowFocusHandlerCommand;	//相应指令
	unsigned char FollowFocusAddress[2];		//外置跟焦器设备地址
	float FollowFocusAngle;									//实时角度
	float FollowFocusAngleInterval;					//对应电位器的角度刻度
	unsigned char FollowFocusCommandFlag;		//下发指令标志
	// unsigned char FollowFocusTxFlag;				//发送数据标志
	unsigned char FollowFocusConectFlag;		//连接标志
	unsigned int FollowFocusTxErrorTime;		//连接断开后重连超时时间
	
	unsigned int FollowTime;								//运行到预置点时间
	float FollowFocusMinAngle;							//最小角度
	float FollowFocusMaxAngle;							//最大角度
	float FollowFocusAngle1;								//预置点1角度
	float FollowFocusAngle2;								//预置点2角度
	float FollowFocusAngle3;								//预置点3角度
	float FollowFocusAngle4;								//预置点4角度
	float FollowFocusAngleTmp;							//同步角度暂存
	float FollowFocusAngleTarget;						//目标角度
	
	unsigned char		FollowFocusMinAngleFlag: 1;											//读取到最小角度标志
	unsigned char		FollowFocusMaxAngleFlag: 1;											//读取到最大角度标志
	unsigned char		FollowFocusMinAngleAndMaxAngleSetFlag: 1;				//自动寻找限位点完成标志							
	unsigned char		FollowFocusMinAngleAndMaxAngleCommandFlag: 1;		//下发自动寻找限位点指令				
	unsigned char		FollowFocusReaReadyOk: 1;									
	unsigned char		GoPointStop: 1;	
	unsigned char		A5: 1;									
	unsigned char		A6: 1;	
	
	unsigned char		SetP1Flag: 1;							//同步设置位置1标志
	unsigned char		SetP2Flag: 1;							//同步设置位置2标志
	unsigned char		SetP3Flag: 1;							//同步设置位置3标志
	unsigned char		SetP4Flag: 1;							//同步设置位置4标志
	unsigned char		ResetP1Flag: 1;						//同步取消位置1标志
	unsigned char		ResetP2Flag: 1;						//同步取消位置2标志
	unsigned char		ResetP3Flag: 1;						//同步取消位置3标志
	unsigned char		ResetP4Flag: 1;						//同步取消位置4标志
	
	unsigned char		CompleteSetP1Flag: 1;		//完成设置位置1记录,跟焦器重连时记得清除
	unsigned char		CompleteSetP2Flag: 1;		//完成设置位置2记录,跟焦器重连时记得清除
	unsigned char		CompleteSetP3Flag: 1;		//完成设置位置3记录,跟焦器重连时记得清除
	unsigned char		CompleteSetP4Flag: 1;		//完成设置位置4记录,跟焦器重连时记得清除
	unsigned char		GoP1Flag: 1;						//运行到位置1标志
	unsigned char		GoP2Flag: 1;						//运行到位置2标志
	unsigned char		GoP3Flag: 1;						//运行到位置3标志
	unsigned char		GoP4Flag: 1;						//运行到位置4标志
	
	unsigned char 	zoom_record_data;			//自复位电位器
	unsigned char 	zoom_direction;
	unsigned char 	zoom_flag;						
	
	unsigned short int follow_focus_syschronous_movement_lock_position;	//	记录同步前电位器的值,同步后电位器的值变化很大才解锁
};
extern	struct	Focus_Motor_Control	FollowFocus1;

//读取ID、修改ID、限位自动巡查、设置预置点、删除预置点指令下发
extern 	unsigned char gFollowFocusCommandInterval;
extern	unsigned char gFollowFocusCommandFlag;
extern 	unsigned char gFollowFocusGoPointCommandFlag;

extern 	unsigned char gFollowFocusGoPointCommandInterval;

void FollowFocus_Data_Init(void);
void uart_init3(u32 bound);
void UART3_DMA_Tx_Init(void);
void UART3_DMA_Rx_Init(void);
void DMA_tx3(unsigned char *data,unsigned short int size);
void usaet3_data_send(unsigned char addr1,unsigned char addr2,unsigned char cla,unsigned char ins,unsigned char *data,unsigned short int size);

void follow_focus_point_set_or_reset(void);		//外置跟焦器,预置点设置与取消

void follow_focus_command(void);
void follow_focus_command_handle(void);
void follow_focus_synchronous_movement_handle(void);
unsigned char follow_focus_run_time(unsigned int time);
void Follow_Focus_Synchronous_Movement_Over(void);

extern u8	Tx3_Buf[64];
extern u8	Rx3_Buf[64];
extern u16 i_Rx3_Buf;

void Follow_Focus_Contral(void);

#endif


