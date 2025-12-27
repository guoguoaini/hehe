#ifndef __DJI_SDK_H
#define __DJI_SDK_H	 
#include "sys.h" 
#include "usart.h"

#define DJI_ENABLE 	1
#define CAN1_RX0_INT_ENABLE	1

#define YAW_SPEED_VALUE			2000		// (0~3600)		// 平移
#define PITCH_SPEED_VALUE		1500		// (0~3600)		// 俯仰
#define ROOL_SPEED_VALUE		1200		// (0~3600)		// 横滚

extern unsigned char focus_record_data_change;
typedef struct  
{		
	unsigned char SOF;
	unsigned short VerAndLen;
	unsigned char CmdType;
	unsigned char ENC;
	unsigned char RES[3];
	unsigned char SEQ[2];
	unsigned char DATA[64];
	unsigned char DATALen;
	unsigned short CRC_16;
	unsigned int CRC_32;
	
	unsigned char CRC_16_OK;
	unsigned char CRC_32_OK;
	unsigned short RxMessageBufPos;	
}DJI_SDK_RX_STRUCT;
extern	DJI_SDK_RX_STRUCT	DJI_SDK_RX;

typedef struct 
{		
	unsigned char TxFlag;
	unsigned int TxFlagIntervalTime;
	unsigned short TxMessageBufPos;	
	unsigned char CommandReady;
	
	unsigned short TxDataLen;
	unsigned short NewSendCommandLen;
	unsigned short TxSendDataPos;
	
	unsigned char camera_stabilizer_control;
	
}DJI_SDK_TX_STRUCT;
extern DJI_SDK_TX_STRUCT DJI_SDK_TX;

typedef struct 
{
	unsigned int tick;
	
	short yaw_angle;
	short roll_angle;
	short pitch_angle;
	short yaw_speed;
	short pitch_speed;
	short roll_speed;
	unsigned char set_point_num;
	unsigned char set_follow_focus_point_num;
	unsigned char camera_rec_state;		//相机录制状态
	unsigned char motor_dormancy_state;		//电机休眠状态
		
	short go_yaw_angle;
	short go_roll_angle;
	short go_pitch_angle;
	unsigned short go_follow_focus_position;
	unsigned int go_point_time;
		
	unsigned char follow_focus_calibration_status;	// 跟焦器是否校准
		
	unsigned short follow_focus_position;
	unsigned char syschronous_movement_state;
	unsigned char syschronous_movement_cmd_send_time;
	
	unsigned char follow_focus_syschronous_movement_state;	// 跟焦器同步运动状态
	unsigned short int follow_focus_syschronous_movement_target_position;	// 跟焦器同步运行目标位置
	float follow_focus_syschronous_movement_current_position;	//跟焦器同步运动当前位置
	unsigned int follow_focus_syschronous_movement_interval_time;	//	跟焦器同步运动间隔时间
	unsigned short follow_focus_syschronous_movement_interval_value;	//	跟焦器同步运动间隔时间按比例缩放
	float follow_focus_syschronous_movement_interval_scale;	// 跟焦器同步运动间隔刻度
	unsigned short follow_focus_syschronous_movement_direction;	// 跟焦器同步运动方向
	unsigned char follow_focus_syschronous_movement_lock;	//	同步运动后锁定,关闭同步开关后解锁
	unsigned short follow_focus_syschronous_movement_lock_position;	//	记录同步前电位器的值,同步后电位器的值变化很大才解锁
	
	
	unsigned int follow_focus_one_move_tick;
	unsigned char follow_focus_one_move_state;	//跟焦器自己同步运动
		
	unsigned char camera_center_focus_state;		//相机中心对焦状态
		
	struct
	{
		unsigned char p1_set_flag;
		unsigned char p2_set_flag;
		unsigned char p3_set_flag;
		unsigned char p4_set_flag;
		struct
		{
			short p1;
			short p2;
			short p3;
			short p4;
		}yaw_point;
		
		struct
		{
			short p1;
			short p2;
			short p3;
			short p4;
		}roll_point;
		
		struct
		{
			short p1;
			short p2;
			short p3;
			short p4;
		}pitch_point;
	}three_axis_point;
	
	struct
	{
		unsigned short 	p1;
		unsigned short  p2;
		unsigned short  p3;
		unsigned short  p4;
		unsigned char p1_set_flag;
		unsigned char p2_set_flag;
		unsigned char p3_set_flag;
		unsigned char p4_set_flag;
	}follow_focus_point;
	
	unsigned char go_p1_flag;
	unsigned char go_p2_flag;
	unsigned char go_p3_flag;
	unsigned char go_p4_flag;
	
	struct{
		unsigned int tick;
		unsigned int all_time;
		unsigned int now_tick;
		unsigned char state;
		unsigned char package;
		unsigned char package_amount;
		unsigned char surplus_time;
		unsigned char interval_tim;
		struct{
			unsigned char yaw_direction;
			unsigned char roll_direction;
			unsigned char pitch_direction;
		}direction;
		struct{
			short	yaw_angle;
			short	roll_angle;
			short	pitch_angle;
		}target_position;
		struct{
			float yaw_angle;
			float roll_angle;
			float pitch_angle;
		}now_position;
		struct{
			float yaw;
			float roll;
			float pitch;
		}interval_position;
	}camera_stabilizer_sys_run_package;
	
	unsigned char dji_ronin_follow_mode;
}DJI_SDK_DATA_STRUCT;
extern	DJI_SDK_DATA_STRUCT	DJI_SDK_DATA;

void camera_stabilizer_sys_run_package_command(void);	// 大疆稳定器三轴同步分包发送控制
void camera_stabilizer_sys_run_package_handle(void); // 大疆稳定器三轴同步分包发送

extern unsigned char SDKBuff_Rx[256];
extern unsigned char SDKBuff_Tx[0x200];
extern unsigned short SEQValue;

void crc_test(void);
unsigned char CAN1_Mode_Init(unsigned char tsjw,unsigned char tbs2,unsigned char tbs1,unsigned short brp,unsigned char mode);
unsigned char CAN1_Send_Msg(unsigned char* msg,unsigned char len);
unsigned char CAN1_Receive_Msg(unsigned char *buf);

void Camera_Stabilizer_Response_Handler(void);	// 应答帧处理函数
//控制外置跟焦电机慢慢转动
void DJI_Follow_Focus_Moto_Set(void);
void cmd_test(void);
void YG_DJI_yaw_control(void);
void YG_DJI_pitch_control(void);
void YG_DJI_roll_control(void);
void YG_DJI_Camera_Stabilizer_control(void);
void DJI_Follow_Focus_control( unsigned short int focus_ad_value );	// 跟焦器控制
void DJI_Camera_Stabilizer_Set(void); // 稳定器预置点、录制等
void DJI_Camera_Stabilizer_Synchronous_Movement(unsigned int time);	// 大疆稳定器同步移动数据处理
void DJI_Camera_Stabilizer_Synchronous_Movement_Over( unsigned char cmd);	// 大疆稳定器同步移动结束
void DJI_Camera_Stabilizer_Synchronous_Movement_Control(void); // 大疆稳定器同步移动控制
unsigned char Check_v_AD_chuange_focus(unsigned short int data,unsigned short int Record_data); // 跟焦器值变化检测
void YG_DJI_iris_control(void);
//////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////
// 2.3.4.1 云台位置控制
void Camera_Stabilizer_Position_Control(
	short yaw_angle,
	short roll_angle,
	short pitch_angle,
	unsigned char ctrl,
	unsigned char time_for_action);
///////////////////////////////
// 2.3.4.2 云台速度控制
unsigned char Camera_Stabilizer_Speed_Control(
	unsigned short yaw_speed,
	unsigned short roll_speed,
	unsigned short pitch_speed,
	unsigned char ctrl);
///////////////////////////////
// 2.3.4.3 云台信息获取
void Camera_Stabilizer_Information(
	unsigned char ctrl);
///////////////////////////////
// 2.3.4.4 云台限位角度设置
void Camera_Stabilizer_Set_Limit_angle(
	unsigned char ctrl,				// 0x00:无操作   0x01:设置手持云台限位角度
	unsigned char pitch_max,	// 最大俯仰轴角度: 0~145
	unsigned char pitch_min,	// 最小俯仰轴角度: 0~55
	unsigned char yaw_max,		// 最大平移轴角度: 0~179
	unsigned char yaw_min,		// 最小平移轴角度: 0~179
	unsigned char roll_max,		// 最大横滚轴角度: 0~30
	unsigned char rool_min		// 最小横滚轴角度: 0~30
);
///////////////////////////////
// 2.3.4.5 云台限位角度获取
/*
ctrl:			
0x00: 无操作
0x01: 获取限位角度
*/
// 应答帧7byte
void Camera_Stabilizer_Get_Limit_angle(
	unsigned char ctrl);
///////////////////////////////
// 2.3.4.6 云台电机力度设置
void Camera_Stabilizer_Set_Motor_Stiffness(
	unsigned char ctrl,				// 0x00:无操作   0x01:设置云台电机力度设置
	unsigned char pitch_stiffness,	// 俯仰角电机力度: 0~100
	unsigned char roll_stiffness,		// 横滚角电机力度: 0~100
	unsigned char yaw_stiffness			// 平移角电机力度: 0~100
);
///////////////////////////////
// 2.3.4.7 云台电机力度获取		0x0E 0x06
/*
ctrl:			
0x00: 无操作
0x01: 获取
*/
/*
应答帧4byte
return_code	1byte
pitch_stiffness 1byte 0~100
yaw_stiffness 1byte 0~100
toll_stiffness 1byte 0~100
*/
void Camera_Stabilizer_Get_Motor_Stiffness(
	unsigned char ctrl	
	);

///////////////////////////////
// 2.3.4.8 云台参数推送设置		0x0E 0x07
/*
ctrl:			
0x00: 无操作
0x01: 推送使能
0x02: 推送禁用
*/
void Camera_Stabilizer_Set_Push_Parameters_Flag(
	unsigned char ctrl	
	);

///////////////////////////////
// 2.3.4.8 云台参数推送设置		0x0E 0x07
/*
ctrl:			
0x00: 无操作
0x01: 推送使能
0x02: 推送禁用
*/
void Camera_Stabilizer_Set_Push_Parameters_Flag(
	unsigned char ctrl	
	);

///////////////////////////////
// 2.3.4.9 云台参数推送		0x0E 0x08
/*
ctrl
[0] - 角度信息有效标志
0: 无效
1: 有效
[1] - 角度限位信息有效标志
0: 无效
1: 有效
[2] - 电机力度信息有效标志
0: 无效
1: 有效
[3:7]	- 无
*/
void Camera_Stabilizer_Push_Parameters(
	unsigned char ctrl,
	short yaw_angle,						
	short roll_angle,
	short pitcg_angle,
	short yaw_joint_angle,
	short roll_joint_angle,
	short pirch_joint_angle,
	unsigned char pitch_max,		// 0~145
	unsigned char pitch_min,		// 0~55
	unsigned char yaw_max,			// 0~179
	unsigned char yaw_min,			// 0~179
	unsigned char roll_max,			// 0~30
	unsigned char roll_min,			// 0~30
	unsigned char pitch_stiffness,	// 0~100
	unsigned char ywa_stiffness,		// 0~100
	unsigned char roll_stiffness		// 0~100
	);

///////////////////////////////
// 2.3.4.10 SDK版本号获取		0x0E 0x09
/*
ID:			
0x0000000000: 无操作
0x0000000001: DJI R SDK
0x0000000002: 遥控手柄
*/
void Camera_Stabilizer_Get_SDK_Ver(
	unsigned int ID	
	);		
///////////////////////////////
// 2.3.4.12 获取手持云台用户参数		0x0E 0x0B
/*
TYPE:			
0x00: 参数表编号选择。  		0x00: 参数0  0x01: 参数1  0x02: 参数2
0x22: 跟随模式下特殊功能。	暂未用到,具体参看SDK手册。
0x23: 电机特殊功能。				[0]是否关机.  [1-7]保留.
*/
void Camera_Stabilizer_Set_User_Preferences(
	unsigned char TYPE,	
	unsigned char Len,
	unsigned char Value
	);

///////////////////////////////
// 2.3.4.15 云台回中自拍		0x0E 0x0E
/*
mode - 0xFE固定 
cmd:
0x01: 回中
0x02: 自拍
*/
void Camera_Stabilizer_Back_In_The_Middle_And_Selfie(
	unsigned char mode,
	unsigned char cmd
	);
	
///////////////////////////////
// 2.3.4.18 云台智能跟随设置		0x0E 0x11
/*
value: 0x03 切换状态
*/
void Camera_Stabilizer_track_mode_switch(
	unsigned char value
	);
	
///////////////////////////////
// 2.3.4.19 跟焦器电机控制		0x0E 0x12
/*
ID - 命令子ID
0x00: reserved
0x01: 跟焦器位置控制(固定)
0x02: 跟焦器电机校准
control_type - 控制类型
0x00: 跟焦控制
data_len - 数据长度,固定2byte
0x02: 2byte
data - 绝对位置
*/
void Camera_Stabilizer_Follow_Focus_Motor_Control(
	unsigned char ID,
	unsigned char control_type,
	unsigned char data_len,
	unsigned short data
	);

///////////////////////////////
// 2.3.4.19 跟焦器电机校准		0x0E 0x12
/*
ID - 命令子ID
0x00: reserved
0x01: 跟焦器位置控制
0x02: 跟焦器电机校准(固定)
motor_type - 电机类型
0x00: 跟焦器电机,固定
cmd - 指令
0x00: 无控制
0x01: 自动校准
0x02: 手动校准
0x03: reserved
0x04: 设置校准最小行程点
0x05: 设置校准最大行程点
0x06: 停止校准
其他: 保留
*/
void Camera_Stabilizer_Follow_Focus_Motor_Calibration(
	unsigned char ID,
	unsigned char motor_type,
	unsigned char cmd
	);

///////////////////////////////
// 2.3.4.19 跟焦器电机位置获取		0x0E 0x12
/*
ID - 命令子ID
0x00: reserved
0x01: 跟焦器位置控制
0x02: 跟焦器电机校准
0x15: 跟焦器当前行程位置获取(固定)
motor_type - 电机类型
0x00: 跟焦器电机,固定
*/
//应答帧
/*
return_code - 返回码(参考2.3.2) 
ID - 命令子ID,同上
motor_type - 电机类型,同上
limit_state - 限位校准状态
0x01: 未校准
0x02: 校准中
0x03: 已校准
position - 当前位置
2 byte  (0~4095)
*/
//
void Camera_Stabilizer_Get_Follow_Focus_Motor_Position(
	unsigned char ID,
	unsigned char motor_type
	);

///////////////////////////////
// 2.3.5.1 第三方相机动作控制		0x0D 0x00
/*
cmd - 命令
0x0001: 拍照
0x0002: 停止拍照
0x0003: 开始录制
0x0004: 停止录制
0x0005: 中心对焦
0x000B: 结束中心对焦
*/
void Camera_Stabilizer_Camera_Control(
	unsigned short cmd
	);

///////////////////////////////
// 2.3.5.2 第三方相机状态获取		0x0D 0x00
/*
cmd - 命令
0x01: 查询录像状态
其他: 无
*/
///////////////
//应答帧
/*
return_code - 返回码,参考之前的错误返回码
camera_state - 相机状态
0x00: 不在录像
0x01: 正在录像
*/
//
void Camera_Stabilizer_Get_Camera_State(
	unsigned char cmd
	);

#endif
