
#include "dji_sdk.h"
#include "custom_crc16.h"  
#include "custom_crc32.h" 
#include "control.h"
#include "timer.h"
#include "usart.h"

unsigned char SDKBuff_Rx[256] = {0};
unsigned char SDKBuff_Tx[0x200] = {0};
unsigned short SEQValue = 0;
unsigned char cam_rec_status_flag=0;
extern u8  lanc_cntl_cam_flag;
u8 tracking_enable=0;


u8 frist_time_rec_flag=1;
CanTxMsg TxMessage;
CanRxMsg RxMessage;

u8 set_point_done =0;
u8 lanc_rec_flag=1;
u8  focus_dir_flag=0,zoom_focus_dir_flag=0;							//1是向前，0是向后

int   DJI_zoom_record_data=0;					//add by hwz.
u8   zoom_focus_speed=0;

unsigned char focus_record_data_change = 0;
unsigned char zoom_record_data_change = 0;

//CRC校验
unsigned short check_crc_16(void *data,unsigned int len){
	crc16_t crc16;
	crc16 = crc16_init();
	crc16 = crc16_update(crc16, (void *)data, len);
	crc16 = crc16_finalize(crc16);
	return crc16;
}
//CRC校验
unsigned int check_crc_32(void *data,unsigned int len){
	crc32_t crc32;
	crc32 = crc32_init();
	crc32 = crc32_update(crc32, (void *)data, len);
	crc32 = crc32_finalize(crc32);
	return crc32;
}

// 按照顺序存放,低位在前
void crc_test(void)
{
	crc16_t crc16 = 0;
	crc32_t crc32 = 0;
	
	unsigned char str16[] = {
		0xAA, 0x1A, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00,
		0x22, 0x11, 
	};	// 0xA2 0x42

	unsigned char str32[] = {
		0xAA, 0x1A, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00,
		0x22, 0x11, 0xA2, 0x42, 0x0E, 0x00, 0x20, 0x00,
		0x30, 0x00, 0x40, 0x00, 0x01, 0x14,
	};	// 0x7B 0x40 0x97	0xBE
	unsigned char BufTmp[8] = {0};

	crc16 = crc16_init();
	crc16 = crc16_update(crc16, (void *)str16, sizeof(str16));
	crc16 = crc16_finalize(crc16);
	BufTmp[0] = crc16>>0;		// A2
	BufTmp[1] = crc16>>8;		// 42
	
	crc32 = crc32_init();
	crc32 = crc32_update(crc32, (void *)str32, sizeof(str32));
	crc32 = crc32_finalize(crc32);
	BufTmp[0] = crc32>>0;
	BufTmp[1] = crc32>>8;
	BufTmp[2] = crc32>>16;
	BufTmp[3] = crc32>>24;
	BufTmp[7]++;
}

//指令测试
void cmd_test(void)
{
	
	Camera_Stabilizer_Set_Push_Parameters_Flag(0x02);
	utlisDelay(5000);
	while(1){
//		unsigned char pos = 0;
//		unsigned char res = 0;
//		unsigned char DataTmp[64] = {0xAA,0x1A,0x00,0x03,0x00,0x00,0x00,0x00,0x22,0x11,0xA2,0x42,0x0E,0x00,0x20,0x00,0x30,0x00,0x40,0x00,0x01,0x14,0x7B,0x40,0x97,0xBE};
		
//		pos = 0;
//		res=CAN1_Send_Msg(DataTmp+pos,8);//发送8个字节 
//		pos += 8;
//		utlisDelay( 100 );
//		res=CAN1_Send_Msg(DataTmp+pos,8);//发送8个字节 
//		pos += 8;
//		utlisDelay( 100 );
//		res=CAN1_Send_Msg(DataTmp+pos,8);//发送8个字节 
//		pos += 8;
//		utlisDelay( 100 );
//		res=CAN1_Send_Msg(DataTmp+pos,2);//发送2个字节 
//		pos += 2;
//		utlisDelay(5000);
			
//			if(DJI_SDK_TX.TxFlag == 0){
//				Camera_Stabilizer_Information(0x01);	// 获取姿态角,同步的时候用姿态角
//				Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);
//			}
//			utlisDelay(5000);
			
		Camera_Stabilizer_Position_Control(0x2000,0x3000,0x4000,0x01,0x14);
//		Camera_Stabilizer_Information(0x01);
		utlisDelay(5000);
//		Camera_Stabilizer_Information(0x02);
//		utlisDelay(5000);
	}
}

/////////////////////////////////////////////////////
//下发数据
/*
Len
[15:10]	- 版本号 默认为0
[9:0]	- 整个帧的长度
注: LSB is first

CmdType
[4:0]
0: 发送后不需要应答
1: 发送后需要应答，不应答也可以
2-31: 发送后必须应答
[5]	-	帧类型
0: 命令帧
1: 应答帧
[7:6] - 保留 默认为0

ENC
[4:0]	-	加密时补充字节长度(加密必须16字节对齐)
[7:5] - 加密类型
0: 不加密
1: AES256加密

RES - 保留字段
SEQ - 序列号
CRC-16 - 帧头校验(前面的数据)
DATA - 数据段
CRC-32 - 帧校验(整个帧)
*/
unsigned short Camera_Stabilizer_Tx_Data_Format(
	void *dst,
	void *data,unsigned short dataLen,
	unsigned char CmdType,
	unsigned char ENC,
	void *RES,
	void *SEQ)
{
	
	unsigned char *d = dst;
	unsigned char *resTmp = RES;
	// unsigned char *seqTmp = SEQ;
	unsigned short Len = dataLen + 16;
	unsigned short crc16Tmp = 0;
	unsigned int crc32Tmp = 0;

	DJI_SDK_TX.TxMessageBufPos = 0;
	
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = 0xAA;						//协议头
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = Len;							//数据长度2字节
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = Len>>8;	
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = CmdType;					//指令
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = ENC;							//是否加密
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = *(resTmp+0);			//保留字段3个字节
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = *(resTmp+1);
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = *(resTmp+2);
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = SEQValue>>0;			//数据包的序列号
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = SEQValue>>8;SEQValue++;
	crc16Tmp = check_crc_16(d,10);													//帧头校验
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = crc16Tmp>>0;
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = crc16Tmp>>8;
	memcpy(d + DJI_SDK_TX.TxMessageBufPos,data,dataLen);		//数据
	DJI_SDK_TX.TxMessageBufPos += dataLen;
	crc32Tmp = check_crc_32(d,12+dataLen);									//整个数据包的校验
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = crc32Tmp>>0;
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = crc32Tmp>>8;
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = crc32Tmp>>16;
	*(d + DJI_SDK_TX.TxMessageBufPos++ ) = crc32Tmp>>24;
	
	DJI_SDK_TX.TxDataLen += Len;
	
//	if(DJI_SDK_TX.CommandReady){
			DJI_SDK_TX.TxFlag = 1;
			DJI_SDK_TX.TxFlagIntervalTime = 0;
//	}
			
	return Len;
}

///////////////////////////////
// 2.3.4.1 云台位置控制
/*
ctrl:
[7:4] - 保留 设置0
[3] - pitch轴
0: 有效
1: 无效
[2]	- roll轴
0: 有效
1: 无效
[1]	-	yaw轴
0: 有效
1: 无效
[0]
0: 增量控制
1: 绝对控制
*/
void Camera_Stabilizer_Position_Control(
	short yaw_angle,
	short roll_angle,
	short pitch_angle,
	unsigned char ctrl,
	unsigned char time_for_action)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
		
	Data[pos++] = 0x0E;
	Data[pos++] = 0x00;
	Data[pos++] = yaw_angle>>0;
	Data[pos++] = yaw_angle>>8;
	Data[pos++] = roll_angle>>0;
	Data[pos++] = roll_angle>>8;
	Data[pos++] = pitch_angle>>0;
	Data[pos++] = pitch_angle>>8;
	Data[pos++] = ctrl;
	Data[pos++] = time_for_action;
	
	// if(DJI_SDK_TX.TxFlag == 0)	
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);		//命令帧，需要应答，不加密
	
}

///////////////////////////////
// 2.3.4.2 云台速度控制
/*
ctrl:			
[7]
0: 释放速度控制权
1: 接手速度控制权
[6:4] - 保留 设置0
[3]
0: 移动速度不会考虑相机焦距的影响
1: 移动速度会考虑相机焦距的影响
[2:0]	- 保留 设置0
*/

unsigned char Camera_Stabilizer_Speed_Control(
	unsigned short yaw_speed,
	unsigned short roll_speed,
	unsigned short pitch_speed,
	unsigned char ctrl)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x01;
	
	Data[pos++] = yaw_speed>>0;
	Data[pos++] = yaw_speed>>8;
	Data[pos++] = roll_speed>>0;
	Data[pos++] = roll_speed>>8;
	Data[pos++] = pitch_speed>>0;
	Data[pos++] = pitch_speed>>8;
	Data[pos++] = ctrl;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x00,0x00,RES,SEQ);		//不需要应答
	
	return 0;
}

///////////////////////////////
// 2.3.4.3 云台信息获取
/*
ctrl:			
0x00: 无操作
0x01: 获取云台姿态角
0x02: 获取云台关节角
*/
// 应答帧8byte
void Camera_Stabilizer_Information(
	unsigned char ctrl
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x02;
	
	Data[pos++] = ctrl;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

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
)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x03;
	
	Data[pos++] = ctrl;
	Data[pos++] = pitch_max;
	Data[pos++] = pitch_min;
	
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.5 云台限位角度获取
/*
ctrl:			
0x00: 无操作
0x01: 获取限位角度
*/
// 应答帧7byte
void Camera_Stabilizer_Get_Limit_angle(
	unsigned char ctrl	
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x04;
	
	Data[pos++] = ctrl;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.6 云台电机力度设置
void Camera_Stabilizer_Set_Motor_Stiffness(
	unsigned char ctrl,				// 0x00:无操作   0x01:设置云台电机力度设置
	unsigned char pitch_stiffness,	// 俯仰角电机力度: 0~100
	unsigned char roll_stiffness,		// 横滚角电机力度: 0~100
	unsigned char yaw_stiffness			// 平移角电机力度: 0~100
)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x05;
	
	Data[pos++] = ctrl;
	Data[pos++] = pitch_stiffness;
	Data[pos++] = roll_stiffness;
	Data[pos++] = yaw_stiffness;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x06;
	
	Data[pos++] = ctrl;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x07;
	
	Data[pos++] = ctrl;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
	{	//数据初始化
		DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value = 50;
	}
}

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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x07;
	
	Data[pos++] = ctrl;
	Data[pos++] = yaw_angle;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x09;
	
	Data[pos++] = ID>>24;
	Data[pos++] = ID>>16;
	Data[pos++] = ID>>8;
	Data[pos++] = ID>>0;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.11 外部设备控制命令推送		0x0E 0x0A
/*
TYPE:			
0x00: 未知遥控器
0x01: 摇杆遥控器
0x02: 拨轮遥控器
*/

unsigned char External_Device_Control_Command(
		unsigned char ctrl,
    int16_t pitch_speed,  		
    int16_t roll_speed,
		int16_t yaw_speed
    )
{
    unsigned char Data[64] = {0};
    unsigned char pos = 0;
    unsigned char RES[3] = {0x00, 0x00, 0x00};
    unsigned char SEQ[2] = {0x22, 0x11};
    
    // 设置命令头和命令ID (cmdset=0x0e, cmdid=0x0a)
    Data[pos++] = 0x0E;  // cmdset
    Data[pos++] = 0x0A;  // cmdid
 
    Data[pos++] = ctrl;
		
    Data[pos++] = pitch_speed >> 0; // Pitch速度低字节
    Data[pos++] = pitch_speed >> 8; // Pitch速度高字节    
    Data[pos++] = roll_speed >> 0;  // Roll速度低字节
    Data[pos++] = roll_speed >> 8;  // Roll速度高字节
    Data[pos++] = yaw_speed >> 0;   // Yaw速度低字节
    Data[pos++] = yaw_speed >> 8;   // Yaw速度高字节
    
    
    Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx + DJI_SDK_TX.TxDataLen, Data, pos, 0x00, 0x00, RES, SEQ);
    
    return 0;
}
///////////////////////////////
// 2.3.4.11 外部设备控制命令推送		0x0E 0x0A
/*
TYPE:			
0x00: 未知遥控器
0x01: 摇杆遥控器
0x02: 拨轮遥控器
*/

unsigned char External_Device_Control_Command2(
		unsigned char ctrl,
		int16_t dial_speed
    )
{
    unsigned char Data[64] = {0};
    unsigned char pos = 0;
    unsigned char RES[3] = {0x00, 0x00, 0x00};
    unsigned char SEQ[2] = {0x22, 0x11};
    
    // 设置命令头和命令ID (cmdset=0x0e, cmdid=0x0a)
    Data[pos++] = 0x0E;  // cmdset
    Data[pos++] = 0x0A;  // cmdid
 
    Data[pos++] = ctrl;
		
    Data[pos++] = dial_speed >> 0;   // 速度低字节
    Data[pos++] = dial_speed >> 8;   // 速度高字节
    
    
    Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx + DJI_SDK_TX.TxDataLen, Data, pos, 0x00, 0x00, RES, SEQ);
    
    return 0;
}
///////////////////////////////
// 2.3.4.12 设置手持云台用户参数		0x0E 0x0C
/*
TYPE:			
0x00: 参数表编号选择。 0x00: 参数0  0x01: 参数1  0x02: 参数2
0x22: 跟随模式下特殊功能。 暂未用到,具体参看SDK手册。
0x23: 电机特殊功能。 [0]是否关机.  [1-7]保留.
*/
void Camera_Stabilizer_Set_User_Preferences(
	unsigned char TYPE,	
	unsigned char Len,
	unsigned char Value
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x0C;
	
	Data[pos++] = TYPE;
	Data[pos++] = Len;
	Data[pos++] = Value;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.15 云台回中自拍		0x0E 0x0E
/*
mode - 0xFE 固定 
cmd:
0x01: 回中
0x02: 自拍
*/
void Camera_Stabilizer_Back_In_The_Middle_And_Selfie(
	unsigned char mode,
	unsigned char cmd
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x0E;
	
	Data[pos++] = mode;
	Data[pos++] = cmd;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.18 云台智能跟随设置		0x0E 0x11
/*
value: 0x03 切换状态
*/
void Camera_Stabilizer_track_mode_switch(
	unsigned char value
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x11;
	
	Data[pos++] = value;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.19 跟焦器电机控制		0x0E 0x12
/*
ID - 命令子ID
0x00: reserved
0x01: 跟焦器位置控制(固定)
0x02: 跟焦器电机校准
control_type - 控制类型
0x00: 跟焦控制(固定)
data_len - 数据长度,固定2byte
0x02: 2byte
data - 绝对位置
*/
void Camera_Stabilizer_Follow_Focus_Motor_Control(
	unsigned char ID,
	unsigned char control_type,
	unsigned char data_len,
	unsigned short data
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x12;
	
	ID = 0x01;
	Data[pos++] = ID;
	Data[pos++] = control_type;
	Data[pos++] = data_len;
	Data[pos++] = data>>0;
	Data[pos++] = data>>8;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x00,0x00,RES,SEQ);
	
}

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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x12;
	
	ID = 0x02;
	Data[pos++] = ID;
	Data[pos++] = motor_type;
	Data[pos++] = cmd;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.4.19 跟焦器电机校准		0x0E 0x12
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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0E;
	Data[pos++] = 0x12;
	
	ID = 0x15;
	Data[pos++] = ID;
	Data[pos++] = motor_type;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}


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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0D;
	Data[pos++] = 0x00;
	
	Data[pos++] = cmd>>0;
	Data[pos++] = cmd>>8;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

///////////////////////////////
// 2.3.5.2 第三方相机状态获取		0x0D 0x00
/*
cmd - 命令
0x01: 查询录像状态(固定)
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
	)
{
	unsigned char Data[64] = {0};
	unsigned char pos = 0;
	unsigned char RES[3] = {0x00,0x00,0x00};
	unsigned char SEQ[2] = {0x22,0x11};
	
	Data[pos++] = 0x0D;
	Data[pos++] = 0x01;
	
	Data[pos++] = cmd>>0;
	
	// if(DJI_SDK_TX.TxFlag == 0)
		Camera_Stabilizer_Tx_Data_Format(SDKBuff_Tx+DJI_SDK_TX.TxDataLen,Data,pos,0x03,0x00,RES,SEQ);
	
}

/////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////
//CAN初始化
//tsjw:重新同步跳跃时间单元.范围:CAN_SJW_1tq~ CAN_SJW_4tq
//tbs2:时间段2的时间单元.   范围:CAN_BS2_1tq~CAN_BS2_8tq;
//tbs1:时间段1的时间单元.   范围:CAN_BS1_1tq ~CAN_BS1_16tq
//brp :波特率分频器.范围:1~1024; tq=(brp)*tpclk1
//波特率=Fpclk1/((tbs1+1+tbs2+1+1)*brp);
//mode:CAN_Mode_Normal,普通模式;CAN_Mode_LoopBack,回环模式;
//Fpclk1的时钟在初始化的时候设置为42M,如果设置CAN1_Mode_Init(CAN_SJW_1tq,CAN_BS2_6tq,CAN_BS1_7tq,3,CAN_Mode_LoopBack);
//则波特率为:42M/((6+7+1)*3)=1000Kbps
//返回值:0,初始化OK;
//    其他,初始化失败; 
unsigned char CAN1_Mode_Init(unsigned char tsjw,unsigned char tbs2,unsigned char tbs1,unsigned short brp,unsigned char mode)
{

  	GPIO_InitTypeDef 				GPIO_InitStructure; 
	  CAN_InitTypeDef        	CAN_InitStructure;
  	CAN_FilterInitTypeDef  	CAN_FilterInitStructure;
#if CAN1_RX0_INT_ENABLE 
   	NVIC_InitTypeDef  NVIC_InitStructure;
#endif
    //使能相关时钟
	  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);//使能PORTA时钟	                   											 

  	RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);//使能CAN1时钟	
	
    //初始化GPIO
	  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11| GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;//推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100MHz
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉
    GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化PA11,PA12
	
	  //引脚复用映射配置
	  GPIO_PinAFConfig(GPIOA,GPIO_PinSource11,GPIO_AF_CAN1); //GPIOA11复用为CAN1
	  GPIO_PinAFConfig(GPIOA,GPIO_PinSource12,GPIO_AF_CAN1); //GPIOA12复用为CAN1
	  
  	//CAN单元设置
   	CAN_InitStructure.CAN_TTCM=DISABLE;	//非时间触发通信模式   
  	CAN_InitStructure.CAN_ABOM=DISABLE;	//软件自动离线管理	  
  	CAN_InitStructure.CAN_AWUM=DISABLE;//睡眠模式通过软件唤醒(清除CAN->MCR的SLEEP位)
  	CAN_InitStructure.CAN_NART=ENABLE;	//禁止报文自动传送 
  	CAN_InitStructure.CAN_RFLM=DISABLE;	//报文不锁定,新的覆盖旧的
  	CAN_InitStructure.CAN_TXFP=DISABLE;	//优先级由报文标识符决定 
  	CAN_InitStructure.CAN_Mode= mode;	 //模式设置
  	CAN_InitStructure.CAN_SJW=tsjw;	//重新同步跳跃宽度(Tsjw)为tsjw+1个时间单位 CAN_SJW_1tq~CAN_SJW_4tq
  	CAN_InitStructure.CAN_BS1=tbs1; //Tbs1范围CAN_BS1_1tq ~CAN_BS1_16tq
  	CAN_InitStructure.CAN_BS2=tbs2;//Tbs2范围CAN_BS2_1tq ~	CAN_BS2_8tq
  	CAN_InitStructure.CAN_Prescaler=brp;  //分频系数(Fdiv)为brp+1	
  	CAN_Init(CAN1, &CAN_InitStructure);   // 初始化CAN1 
    
		//配置过滤器
 	  CAN_FilterInitStructure.CAN_FilterNumber=0;	  //过滤器0
  	CAN_FilterInitStructure.CAN_FilterMode=CAN_FilterMode_IdMask; 
  	CAN_FilterInitStructure.CAN_FilterScale=CAN_FilterScale_32bit; //32位 
  	CAN_FilterInitStructure.CAN_FilterIdHigh=0x0000;////32位ID
  	CAN_FilterInitStructure.CAN_FilterIdLow=0x0000;
  	CAN_FilterInitStructure.CAN_FilterMaskIdHigh=0x0000;//32位MASK
  	CAN_FilterInitStructure.CAN_FilterMaskIdLow=0x0000;
   	CAN_FilterInitStructure.CAN_FilterFIFOAssignment=CAN_Filter_FIFO0;//过滤器0关联到FIFO0
  	CAN_FilterInitStructure.CAN_FilterActivation=ENABLE; //激活过滤器0
  	CAN_FilterInit(&CAN_FilterInitStructure);//滤波器初始化
		
#if CAN1_RX0_INT_ENABLE
	
	  CAN_ITConfig(CAN1,CAN_IT_FMP0,ENABLE);//FIFO0消息挂号中断允许.		    
  
  	NVIC_InitStructure.NVIC_IRQChannel = CAN1_RX0_IRQn;
  	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = CAN1_NVIC_IRQChannelPreemptionPriority ;     // 主优先级为1
  	NVIC_InitStructure.NVIC_IRQChannelSubPriority = CAN1_NVIC_IRQChannelSubPriority ;            // 次优先级为0
  	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  	NVIC_Init(&NVIC_InitStructure);
#endif

	return 0;
	
	memset(&DJI_SDK_DATA,0,sizeof(DJI_SDK_DATA));
}   

#if CAN1_RX0_INT_ENABLE	//使能RX0中断
//中断服务函数			   
unsigned short RxBufLen = 0;
void CAN1_RX0_IRQHandler(void)
{
  CAN_Receive(CAN1, 0, &RxMessage);
	
	if( RxMessage.StdId == 0x222){
		if( RxMessage.Data[0] == 0xAA ){
			RxBufLen = 0;
			DJI_SDK_RX.RxMessageBufPos = 0;
			DJI_SDK_RX.SOF = RxMessage.Data[DJI_SDK_RX.RxMessageBufPos++];	// 帧头
			DJI_SDK_RX.VerAndLen = (RxMessage.Data[DJI_SDK_RX.RxMessageBufPos+0]<<0) | (RxMessage.Data[DJI_SDK_RX.RxMessageBufPos+1]&0x30)<<8 ;		//数据长度
			DJI_SDK_RX.RxMessageBufPos += 2;	
		}
		memcpy(SDKBuff_Rx+RxBufLen,RxMessage.Data,RxMessage.DLC);
		RxBufLen += RxMessage.DLC;
		if( RxBufLen == DJI_SDK_RX.VerAndLen )
		{
			DJI_SDK_RX.CmdType = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];		// 指令类型
			DJI_SDK_RX.ENC = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];				// 加密设置
			DJI_SDK_RX.RES[0] = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];			// 保留
			DJI_SDK_RX.RES[1] = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];
			DJI_SDK_RX.RES[2] = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];
			DJI_SDK_RX.SEQ[0] = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];			// 序列号
			DJI_SDK_RX.SEQ[1] = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos++];
			
			DJI_SDK_RX.CRC_16 = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos+0] | SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos+1]<<8 ;		// crc16校验，校验前面的数据
			{	// crc16 校验
				unsigned short CrcTmp = 0;
				CrcTmp = check_crc_16(&SDKBuff_Rx[0],DJI_SDK_RX.RxMessageBufPos);
				if( CrcTmp == DJI_SDK_RX.CRC_16){
					DJI_SDK_RX.CRC_16_OK = 1;
				}else{
					DJI_SDK_RX.CRC_16_OK = 0;
				}
			}
			DJI_SDK_RX.RxMessageBufPos += 2;
			
			{	//	数据段
				unsigned short DataLen = DJI_SDK_RX.VerAndLen - 12 - 4;
				memcpy(DJI_SDK_RX.DATA,SDKBuff_Rx+DJI_SDK_RX.RxMessageBufPos,DataLen);
				DJI_SDK_RX.DATALen = DataLen;
				DJI_SDK_RX.RxMessageBufPos += DataLen;
			}
			
			DJI_SDK_RX.CRC_32 = SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos+0] | SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos+1]<<8 | 	
													SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos+2]<<16 | SDKBuff_Rx[DJI_SDK_RX.RxMessageBufPos+3]<<24;		// crc32校验
			{	// crc32 校验
				unsigned int CrcTmp = 0;
				CrcTmp = check_crc_32(SDKBuff_Rx,DJI_SDK_RX.RxMessageBufPos);
				if( CrcTmp == DJI_SDK_RX.CRC_32){
					DJI_SDK_RX.CRC_32_OK = 1;
				}else{
					DJI_SDK_RX.CRC_32_OK = 0;
				}
			}
			DJI_SDK_RX.RxMessageBufPos += 4;
			
			if( DJI_SDK_RX.CRC_16_OK == 1 && DJI_SDK_RX.CRC_32_OK == 1 ){	// 数据正确
				DJI_SDK_RX.CRC_16_OK = DJI_SDK_RX.CRC_16_OK;
				Camera_Stabilizer_Response_Handler();
			}
		}
	}
	// printf("rxbuf[%d]:%d\r\n",i,RxMessage.Data[i]);
}
#endif

// 应答帧处理函数
void Camera_Stabilizer_Response_Handler(void)
{
	
	unsigned char pos = 0;
	unsigned char CmdSet = 0;
	unsigned char CmdID = 0;
	CmdSet = DJI_SDK_RX.DATA[pos++];
	CmdID = DJI_SDK_RX.DATA[pos++];
	
	switch(CmdSet){
		
		case 0x0E :{	// 云台
			
			switch(CmdID){
				
				case 0x00:{
					unsigned char return_code = 0;
					
					if(return_code != 0x00){
						break;
					}
					
				}break;
				
				case 0x02:{	//云台姿态角角度度
					
					unsigned char return_code = 0;
					unsigned char data_type = 0;
					
					return_code = DJI_SDK_RX.DATA[pos++];
					data_type = DJI_SDK_RX.DATA[pos++];
					
					if(return_code != 0x00){
						break;
					}
					
					if(data_type != 0x01){	
						break;
					}
					
					DJI_SDK_DATA.yaw_angle = 0;
					DJI_SDK_DATA.yaw_angle = DJI_SDK_RX.DATA[pos];pos++;
					DJI_SDK_DATA.yaw_angle |= DJI_SDK_RX.DATA[pos]<<8;pos++;
					
					DJI_SDK_DATA.roll_angle = 0;
					DJI_SDK_DATA.roll_angle = DJI_SDK_RX.DATA[pos];pos++;
					DJI_SDK_DATA.roll_angle |= DJI_SDK_RX.DATA[pos]<<8;pos++;
					
					DJI_SDK_DATA.pitch_angle = 0;
					DJI_SDK_DATA.pitch_angle = DJI_SDK_RX.DATA[pos];pos++;
					DJI_SDK_DATA.pitch_angle |= DJI_SDK_RX.DATA[pos]<<8;pos++;
					
					
					if( DJI_SDK_DATA.syschronous_movement_state == 1 ){	//获取角度
					} 
					
					if(DJI_SDK_DATA.set_point_num == 1){
						DJI_SDK_DATA.set_point_num = 0;
						set_point_done =1;
						DJI_SDK_DATA.three_axis_point.p1_set_flag = 1;
						DJI_SDK_DATA.three_axis_point.yaw_point.p1 = DJI_SDK_DATA.yaw_angle;
						DJI_SDK_DATA.three_axis_point.roll_point.p1 = DJI_SDK_DATA.roll_angle;
						DJI_SDK_DATA.three_axis_point.pitch_point.p1 = DJI_SDK_DATA.pitch_angle;
						
					}else if(DJI_SDK_DATA.set_point_num == 2){
						DJI_SDK_DATA.set_point_num = 0;
						set_point_done =2;
						DJI_SDK_DATA.three_axis_point.p2_set_flag = 1;
						DJI_SDK_DATA.three_axis_point.yaw_point.p2 = DJI_SDK_DATA.yaw_angle;
						DJI_SDK_DATA.three_axis_point.roll_point.p2 = DJI_SDK_DATA.roll_angle;
						DJI_SDK_DATA.three_axis_point.pitch_point.p2 = DJI_SDK_DATA.pitch_angle;
						
					}else if(DJI_SDK_DATA.set_point_num == 3){
						DJI_SDK_DATA.set_point_num = 0;
						set_point_done =3;
						DJI_SDK_DATA.three_axis_point.p3_set_flag = 1;
						DJI_SDK_DATA.three_axis_point.yaw_point.p3 = DJI_SDK_DATA.yaw_angle;
						DJI_SDK_DATA.three_axis_point.roll_point.p3 = DJI_SDK_DATA.roll_angle;
						DJI_SDK_DATA.three_axis_point.pitch_point.p3 = DJI_SDK_DATA.pitch_angle;
					
					}else if(DJI_SDK_DATA.set_point_num == 4){
						DJI_SDK_DATA.set_point_num = 0;
						set_point_done =4;
						DJI_SDK_DATA.three_axis_point.p4_set_flag = 1;
						DJI_SDK_DATA.three_axis_point.yaw_point.p4 = DJI_SDK_DATA.yaw_angle;
						DJI_SDK_DATA.three_axis_point.roll_point.p4 = DJI_SDK_DATA.roll_angle;
						DJI_SDK_DATA.three_axis_point.pitch_point.p4 = DJI_SDK_DATA.pitch_angle;
					}
					
					if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 2 ){ // 分段同步运行间隔距离计算
						//pitch
						if( DJI_SDK_DATA.pitch_angle <= 0 ){
							if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle <= 0 ){
								if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle <= DJI_SDK_DATA.pitch_angle ){
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction = 1;	//减
								}else{
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction = 2;	//加
								}
							}else{
								DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction = 2;	//加
							}
						}else{
							if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle <= 0 ){
								DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction = 1;	//减
							}else{
								if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle <= DJI_SDK_DATA.pitch_angle ){
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction = 1;	//减
								}else{
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction = 2;	//加
								}
							}
						}
						//roll
						if( DJI_SDK_DATA.roll_angle <= 0 ){
							if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle <= 0 ){
								if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle <= DJI_SDK_DATA.roll_angle ){
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction = 1;	//减
								}else{
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction = 2;	//加
								}
							}else{
								DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction = 2;	//加
							}
						}else{
							if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle <= 0 ){
								DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction = 1;	//减
							}else{
								if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle <= DJI_SDK_DATA.roll_angle ){
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction = 1;	//减
								}else{
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction = 2;	//加
								}
							}
						}
						//yaw
						if( DJI_SDK_DATA.yaw_angle <= 0 ){
							if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle <= 0 ){
								if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle <= DJI_SDK_DATA.yaw_angle ){
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction = 1;	//减
								}else{
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction = 2;	//加
								}
							}else{
								DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction = 2;	//加
							}
						}else{
							if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle <= 0 ){
								DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction = 1;	//减
							}else{
								if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle <= DJI_SDK_DATA.yaw_angle ){
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction = 1;	//减
								}else{
									DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction = 2;	//加
								}
							}
						}
						
						//分段间隔角度
						//pitch
						if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction == 1){
							float tmp = DJI_SDK_DATA.pitch_angle - DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle;
							DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.pitch = (float)((float)tmp / (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time);
						}
						if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction == 2){
							float tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle -  DJI_SDK_DATA.pitch_angle;
							DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.pitch = (float)((float)tmp / (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time);
						}
						//roll
						if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction == 1){
							float tmp = DJI_SDK_DATA.roll_angle - DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle;
							DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.roll = (float)((float)tmp / (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time);
						}
						if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction == 2){
							float tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle -  DJI_SDK_DATA.roll_angle;
							DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.roll = (float)((float)tmp / (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time);
						}
						//yaw
						if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction == 1){
							float tmp = DJI_SDK_DATA.yaw_angle - DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle;
							DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.yaw = (float)((float)tmp / (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time);
						}
						if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction == 2){
							float tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle -  DJI_SDK_DATA.yaw_angle;
							DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.yaw = (float)((float)tmp / (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time);
						}
						
						//当前角度
						DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle = (float)DJI_SDK_DATA.pitch_angle;
						DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle = (float)DJI_SDK_DATA.roll_angle;
						DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle = (float)DJI_SDK_DATA.yaw_angle;
						
						DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 3;
					}
					
				}break;
				
				case 0x0C:{
					unsigned char return_code = 0;
					unsigned char Type = 0;
					unsigned char Len = 0;
					unsigned char Value[64];
					
					return_code = DJI_SDK_RX.DATA[pos++];
					Type = DJI_SDK_RX.DATA[pos++];
					Len = DJI_SDK_RX.DATA[pos++];
					
					if(return_code != 0x00){
						break;
					}
					
					memcpy(Value,DJI_SDK_RX.DATA+pos,Len);
					
					lora_data_tx.decode.camera_stabilizer_dormancy_led = DJI_SDK_DATA.motor_dormancy_state;
					lora_data_tx.decode.camera_stabilizer_dormancy = 1;
					
				}break;
					
				case 0x0E:{
					unsigned char return_code = 0;
					unsigned char mode = 0;
					unsigned char cmd = 0;
					
					return_code = DJI_SDK_RX.DATA[pos++];
					mode = DJI_SDK_RX.DATA[pos++];
					cmd = DJI_SDK_RX.DATA[pos++];
					
					if(return_code != 0x00){
						break;
					}
					
					lora_data_tx.decode.midpoint = 1;
//					if( mode == 0x00){
//						DJI_SDK_DATA.dji_ronin_follow_mode_switch_ok = 1;
//					}
//					if( mode == 0x02){
//						DJI_SDK_DATA.dji_ronin_follow_mode_switch_ok = 2;
//					}
//					if( mode == 0x03){
//						DJI_SDK_DATA.dji_ronin_follow_mode_switch_ok = 3;
//					}
					
				}break;
				
				case 0x11:{
					unsigned char return_code = 0;
					unsigned char mode = 0;
					unsigned char cmd = 0;
					
					return_code = DJI_SDK_RX.DATA[pos++];
					mode = DJI_SDK_RX.DATA[pos++];
					cmd = DJI_SDK_RX.DATA[pos++];
					
					if(return_code != 0x00){
						break;
					}
					
					lora_data_tx.decode.tracking = 1;
					
				}break;	
				
				case 0x12:{	// 跟焦器
					
					unsigned char return_code = 0;
					unsigned char FollowFocusID = 0;
					unsigned char MotorType = 0;
					
					return_code = DJI_SDK_RX.DATA[pos++];
					FollowFocusID = DJI_SDK_RX.DATA[pos++];
					MotorType = DJI_SDK_RX.DATA[pos++];
					
					if(return_code != 0x00){
						break;
					}
					
					if( FollowFocusID == 0x02 && MotorType == 0x00)		//跟焦器自动校准测试
					{
					}
										
					if(FollowFocusID == 0x15 && MotorType == 0x00){	// 读取跟焦器位置和是否校准
						unsigned short int position_tmp = 0;
						position_tmp = lora_data_rx.decode.focus | (lora_data_rx.decode.focus_H<<8);
						
						DJI_SDK_DATA.follow_focus_calibration_status = DJI_SDK_RX.DATA[pos++];
						DJI_SDK_DATA.follow_focus_position = 0;
						DJI_SDK_DATA.follow_focus_position = DJI_SDK_RX.DATA[pos]<<0;pos++;
						DJI_SDK_DATA.follow_focus_position |= DJI_SDK_RX.DATA[pos]<<8;pos++;
						
						//	if(DJI_SDK_DATA.set_follow_focus_point_num != 0){
						//		DJI_SDK_DATA.follow_focus_position = position_tmp;
						//	}
						if(DJI_SDK_DATA.set_follow_focus_point_num == 1){	//跟焦器预置点
							DJI_SDK_DATA.set_follow_focus_point_num = 0;
							DJI_SDK_DATA.follow_focus_point.p1 = DJI_SDK_DATA.follow_focus_position;
							DJI_SDK_DATA.follow_focus_point.p1_set_flag = 1;
						}else if(DJI_SDK_DATA.set_follow_focus_point_num == 2){
							DJI_SDK_DATA.set_follow_focus_point_num = 0;
							DJI_SDK_DATA.follow_focus_point.p2 = DJI_SDK_DATA.follow_focus_position;
							DJI_SDK_DATA.follow_focus_point.p2_set_flag = 1;
						}else if(DJI_SDK_DATA.set_follow_focus_point_num == 3){
							DJI_SDK_DATA.set_follow_focus_point_num = 0;
							DJI_SDK_DATA.follow_focus_point.p3 = DJI_SDK_DATA.follow_focus_position;
							DJI_SDK_DATA.follow_focus_point.p3_set_flag = 1;
						}else if(DJI_SDK_DATA.set_follow_focus_point_num == 4){
							DJI_SDK_DATA.set_follow_focus_point_num = 0;
							DJI_SDK_DATA.follow_focus_point.p4 = DJI_SDK_DATA.follow_focus_position;
							DJI_SDK_DATA.follow_focus_point.p4_set_flag = 1;
						}
						
						if( DJI_SDK_DATA.follow_focus_syschronous_movement_state == 1 )		// 跟焦器同步运动,获取当前位置
						{
							unsigned int timeTmp = DJI_SDK_DATA.go_point_time;
							DJI_SDK_DATA.follow_focus_syschronous_movement_current_position = DJI_SDK_DATA.follow_focus_position;
							DJI_SDK_DATA.follow_focus_syschronous_movement_interval_time = 0;
							
							if( timeTmp < 1){
								DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;
							}else{
								timeTmp -= 1;
								if(timeTmp == 0){timeTmp = 100;}
								else{timeTmp = timeTmp*100;}
								if( DJI_SDK_DATA.follow_focus_syschronous_movement_target_position >= DJI_SDK_DATA.follow_focus_syschronous_movement_current_position)
								{
									DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 1;	// 加
									DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale = (float)( DJI_SDK_DATA.follow_focus_syschronous_movement_target_position 
									- DJI_SDK_DATA.follow_focus_syschronous_movement_current_position + 0.0f )/(float)( (float)(timeTmp) / (float)DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value );
								}
								else
								{
									DJI_SDK_DATA.follow_focus_syschronous_movement_direction = 2;	// 减
									DJI_SDK_DATA.follow_focus_syschronous_movement_interval_scale = (float)( DJI_SDK_DATA.follow_focus_syschronous_movement_current_position 
									- DJI_SDK_DATA.follow_focus_syschronous_movement_target_position + 0.0f )/(float)( ((float)timeTmp) / (float)DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value );
								}
								DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0x10;
							}
						}
					}
					
				}break;
			
				default: break;
			}
			
		}break;
		
		case 0x0D :{	// 第三方相机
			
			switch(CmdID){
				
				case 0x00:{
					unsigned char return_code = 0;
					
					return_code = DJI_SDK_RX.DATA[pos++];
					if(return_code != 0x00){
						break;
					}
				//	lora_data_tx.key.REC_led = DJI_SDK_DATA.camera_rec_state;
					lora_data_tx.decode.REC = 1;
				}break;
					
				case 0x01:{
					
					unsigned char return_code = 0;
					
					return_code = DJI_SDK_RX.DATA[pos++];
					if(return_code != 0x00){ 
						break;
					}
					
					DJI_SDK_DATA.camera_rec_state = DJI_SDK_RX.DATA[pos++];
//					if(lanc_cntl_cam_flag ==0)
//					{
//						if( DJI_SDK_DATA.camera_rec_state == 0x00 ){
//							lora_data_tx.key.REC_led = 0;	
//							lanc_rec_flag++;	
//							if((lanc_rec_flag%2) > 0)
//										lora_data_tx.key.REC_led  = 1;
//						}
//						else if( DJI_SDK_DATA.camera_rec_state == 0x02 ){
//							lora_data_tx.key.REC_led  = 1;
//							lanc_rec_flag=1;
//						}
//					}

					
				}break;
				
				default: break;
			}
			
		}break;
		
		default: break;
	}
	
}

//can发送一组数据(固定格式:ID为0X12,标准帧,数据帧)	
//len:数据长度(最大为8)				     
//msg:数据指针,最大为8个字节.
//返回值:0,成功;
//		 其他,失败;
unsigned char ErrorConunt = 0;
unsigned char CAN1_Send_Msg(unsigned char* msg,unsigned char len)
{	
  unsigned char mbox;
  unsigned short i=0;
	unsigned short j=0;
  TxMessage.StdId= 0x223;	 	// 标准标识符为0
  TxMessage.ExtId=0;	 			// 设置扩展标示符（29位）
  TxMessage.IDE=0;		 	 		// 使用扩展标识符
  TxMessage.RTR=0;		  		// 消息类型为数据帧，一帧8位
  TxMessage.DLC=len;				// 发送信息
  for(i=0;i<len;i++){
		TxMessage.Data[i]=msg[i];				 // 第一帧信息          
	}
  mbox= CAN_Transmit(CAN1, &TxMessage);   
	
	if(ErrorConunt >= 10){
		ErrorConunt = 0;
		CAN1_Mode_Init(CAN_SJW_1tq,CAN_BS2_3tq,CAN_BS1_10tq,3,CAN_Mode_Normal);//CAN初始化模式,波特率1000Kbps   	// 1 3
		return 3;
	}
	
  i=0;
	j=0;
  while(( (CAN_TransmitStatus(CAN1, mbox)==CAN_TxStatus_Failed) )&&(i<0XFFFF)){
		i++;	//等待发送结束
	}
  while(( (CAN_TransmitStatus(CAN1, mbox)==CAN_TxStatus_Pending) )&&(j<0XFFFF)){
		j++;	//等待发送结束
	}
  if(i>=0XFFF0){
		ErrorConunt++;
		return 1;
	}
  if(j>=0XFFF0){
		ErrorConunt++;
		return 2;
	}
	
	ErrorConunt = 0;
  return 0;		

}
//can口接收数据查询
//buf:数据缓存区;	 
//返回值:0,无数据被收到;
//		 其他,接收的数据长度;
unsigned char CAN1_Receive_Msg(unsigned char *buf)
{		   		   
 	unsigned int i;
	//memset(&RxMessage,0,sizeof(RxMessage));
    if( CAN_MessagePending(CAN1,CAN_FIFO0)==0)return 0;		//没有接收到数据,直接退出 
    CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);//读取数据	
    for(i=0;i<RxMessage.DLC;i++){
			buf[i]=RxMessage.Data[i];  
		}
	return RxMessage.DLC;	
}

/////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////
// 控制接口
// 平移
void YG_DJI_yaw_control(void)
{
	unsigned short speed = 0;
	if(lora_data_rx.ad_val.pan <= Left_max)
	{
		speed = (float)((float)lora_data_rx.ad_val.v_pan/(float)0xFF)*YAW_SPEED_VALUE;
		DJI_SDK_DATA.yaw_speed = (float)((float)(Left_max-lora_data_rx.ad_val.pan)/(float)(Left_max-Left_min))*speed;
	}
	else if(lora_data_rx.ad_val.pan >= Right_min)//摇杆向右
	{
		speed = (float)((float)lora_data_rx.ad_val.v_pan/(float)0xFF)*YAW_SPEED_VALUE;
		DJI_SDK_DATA.yaw_speed = -((float)((float)(lora_data_rx.ad_val.pan-Right_min)/(float)(Right_max-Right_min))*speed);
	}
	else{
		DJI_SDK_DATA.yaw_speed = 0;
	}
}

// 俯仰
void YG_DJI_pitch_control(void)
{
	unsigned short speed = 0;
	if(lora_data_rx.ad_val.titl <= Left_max)
	{
		speed = (float)((float)lora_data_rx.ad_val.v_titl/(float)0xFF)*PITCH_SPEED_VALUE;
		DJI_SDK_DATA.pitch_speed = (float)((float)(Left_max-lora_data_rx.ad_val.titl)/(float)(Left_max-Left_min))*speed;
	}
	else if(lora_data_rx.ad_val.titl >= Right_min)//摇杆向右
	{
		speed = (float)((float)lora_data_rx.ad_val.v_titl/(float)0xFF)*PITCH_SPEED_VALUE;
		DJI_SDK_DATA.pitch_speed = -((float)((float)(lora_data_rx.ad_val.titl-Right_min)/(float)(Right_max-Right_min))*speed);
	}
	else{
		DJI_SDK_DATA.pitch_speed = 0;
	}
}

// 横滚
void YG_DJI_roll_control(void)
{
	unsigned short speed = 0;
	if(lora_data_rx.ad_val.roll <= Left_max)
	{
		speed = (float)((float)roll.RX_V/(float)0xFF)*ROOL_SPEED_VALUE;
		DJI_SDK_DATA.roll_speed = (float)((float)(Left_max-lora_data_rx.ad_val.roll)/(float)(Left_max-Left_min))*speed;
	}
	else if(lora_data_rx.ad_val.roll >= Right_min)//摇杆向右
	{
		speed = (float)((float)roll.RX_V/(float)0xFF)*ROOL_SPEED_VALUE;
		DJI_SDK_DATA.roll_speed = -((float)((float)(lora_data_rx.ad_val.roll-Right_min)/(float)(Right_max-Right_min))*speed);
	}
	else{
		DJI_SDK_DATA.roll_speed = 0;
	}
}
//tracking需要用到不同的计算方式
void YG_DJI_yaw_tracking(void)
{
	  const unsigned short middle_value = 0x80;  // 中间值
    const unsigned short adc_range = 0xFF;
    const int max_speed = 15000;              // 最大转速值
    
    unsigned short adc_value = lora_data_rx.ad_val.pan;
    int speed;
    
    if (adc_value != middle_value)  // 非中间值
    {
        // 使用整数运算，先乘后除以避免精度损失
        speed = (int)((adc_value - middle_value) * max_speed) / adc_range;
        DJI_SDK_DATA.yaw_speed = speed;
    }
    else
    {
        DJI_SDK_DATA.yaw_speed = 0;
    }
}

void YG_DJI_pitch_tracking(void)
{		
	  const unsigned short middle_value = 0x80;  // 中间值
    const unsigned short adc_range = 0xFF;
    const int max_speed = 15000;              // 最大转速值
    
    unsigned short adc_value = lora_data_rx.ad_val.titl;
    int speed;
    
    if (adc_value != middle_value)  // 非中间值
    {
        // 使用整数运算，先乘后除以避免精度损失
        speed = (int)((adc_value - middle_value) * max_speed) / adc_range;
        DJI_SDK_DATA.pitch_speed = speed;
    }
    else
    {
        DJI_SDK_DATA.pitch_speed = 0;
    }		
}

void YG_DJI_roll_tracking(void)
{		
	  const unsigned short middle_value = 0x80;  // 中间值
    const unsigned short adc_range = 0xFF;
    const int max_speed = 15000;              // 最大转速值
	
    
    unsigned short adc_value = lora_data_rx.ad_val.roll;
    int speed;
    
    if (adc_value != middle_value)  // 非中间值
    {
        // 使用整数运算，先乘后除以避免精度损失
        speed = (int)((adc_value - middle_value) * max_speed) / adc_range;
        DJI_SDK_DATA.roll_speed = speed;
    }
    else
    {
        DJI_SDK_DATA.roll_speed = 0;
    }		
}

////////////////////////////////////////////////////////
unsigned char Check_v_AD_chuange_focus(unsigned short int data,unsigned short int Record_data)
{
	if(data>Record_data)	
	{
		if(data-Record_data >= 32)
		{
			return 1;
		}
		else
		{
			return 0;
		}
	}
	else
	{
		if(Record_data-data >= 32)
		{
			return 1;
		}
		else
		{	
			return 0;
		}
	}
}
// 跟焦器控制
u8 foucus_moto_time_start_flag=0;
u16 send_data_time_cnt= 0,now_send_time=0;;
u16 foucus_moto_step=0;									//步数
unsigned short int focus_record_last_data = 0;		//上一次设置的位置

unsigned char dirction_time = 0;
int position_test = 0;
unsigned char position_test_tmp = 0;
unsigned short int focus_record_data = 0;
//unsigned char focus_record_data_change = 0;
void DJI_Follow_Focus_control( unsigned short int focus_ad_value )
{	
//	//先判断是否校准,校准后在发送位置
	if( DJI_SDK_DATA.follow_focus_calibration_status == 0x03 ){
				
		if(DJI_SDK_DATA.follow_focus_syschronous_movement_lock == 1 ){ 	//校准完成
			// 同步运动后锁定
			if( focus_record_data >= DJI_SDK_DATA.follow_focus_syschronous_movement_lock_position ){
				if( focus_record_data - DJI_SDK_DATA.follow_focus_syschronous_movement_lock_position >= 100 ){
					DJI_SDK_DATA.follow_focus_syschronous_movement_lock = 0;
				}
			}else{
				if( DJI_SDK_DATA.follow_focus_syschronous_movement_lock_position - focus_record_data >= 100 ){
					DJI_SDK_DATA.follow_focus_syschronous_movement_lock = 0;
				}
			}

		}else{
			if( focus_record_data_change == 1){
				
					DJI_zoom_record_data=focus_record_data;
					Camera_Stabilizer_Follow_Focus_Motor_Control(0x01,0x00,0x02,focus_record_data);		
			}
			else if(zoom_record_data_change ==1)
			{
				
				DJI_zoom_record_data=focus_record_data;  //以focus_motor为主，在这基础增减
				
				static int previous_zoom = (0x7F<<4); // 初始化为默认值127
			
					
				if(zoom_focus_dir_flag ==1)
					{
						DJI_zoom_record_data =  previous_zoom  +zoom_focus_speed;
						if(DJI_zoom_record_data >= 4000)
							DJI_zoom_record_data =4000;
					}
					else if(zoom_focus_dir_flag ==2)
					{
						DJI_zoom_record_data =  previous_zoom  -zoom_focus_speed;
						if(DJI_zoom_record_data <=100)
						{
							DJI_zoom_record_data =100;
						}
							
					}
					if(DJI_zoom_record_data >=0 || DJI_zoom_record_data <=4095){
						previous_zoom=DJI_zoom_record_data;
						Camera_Stabilizer_Follow_Focus_Motor_Control(0x01,0x00,0x02,DJI_zoom_record_data);		
					}
			}
		}
	}
	else if( DJI_SDK_DATA.follow_focus_calibration_status == 0x01 ){		//未校准
		if( dirction_time >= 220){
			dirction_time = 0;
			Camera_Stabilizer_Follow_Focus_Motor_Calibration(0x02,0x00,0x01);
		}else{
			dirction_time++;
		}
		// 获取跟焦器校准信息
		Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);		
	}else if( DJI_SDK_DATA.follow_focus_calibration_status == 0x02 ){		//校准中
		dirction_time = 0;
		// 获取跟焦器校准信息
		Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);
	}
	else{		
		// 获取跟焦器校准信息
		//DJI_SDK_TX.CommandReady = 1;
	//	Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);
	}
}

//控制外置跟焦电机慢慢转动
void DJI_Follow_Focus_Moto_Set(void)
{
	if(send_data_time_cnt == 10)			//10ms发送一次
	{
		send_data_time_cnt=0;
		if(foucus_moto_step < focus_record_data)		//如果当前的位置还没到
		{
			foucus_moto_step +=1;									//步进
			if(foucus_moto_step >= focus_record_data)
			{
				foucus_moto_step = focus_record_data;					//到达自定位置
				foucus_moto_time_start_flag=0;
			}
			
		}
		else if(foucus_moto_step > focus_record_data)
		{
			foucus_moto_step -=1;									//步进
			if(foucus_moto_step <= focus_record_data)			//到达指定位置
			{
				foucus_moto_step = focus_record_data;
				foucus_moto_time_start_flag=0;
			}			
		}
		Camera_Stabilizer_Follow_Focus_Motor_Control(0x01,0x00,0x02,foucus_moto_step);
		send_data_time_cnt=0;
	}
}
int delta=0;
u8 iris_change_flag=0;
void YG_DJI_iris_control(void)
{
    static int last_iris = 0;
    // 计算 iris 的变化量（考虑回绕）
     int delta = (lora_data_rx.decode2.iris - last_iris + 16) % 16;

    if (delta != 0)  // 旋钮被转动
    {
			iris_change_flag=1;
        if (lora_data_rx.decode2.iris_dir == 0)  // 左旋（current_index++）
						External_Device_Control_Command2(0x02,120); 
        else  // 右旋（current_index--）
						External_Device_Control_Command2(0x02,-120); 
				
				last_iris = lora_data_rx.decode2.iris;  // 更新记录值							
     }
   
		else{
			if(iris_change_flag==1)
			{
				iris_change_flag=0;
				External_Device_Control_Command2(0x02,0);		
		}
		}
		
}

// 稳定器摇杆控制
void YG_DJI_Camera_Stabilizer_control(void)
{
		if(DJI_SDK_DATA.syschronous_movement_state != 0){				//如果是同步镜头跟随，则无法使用摇杆控制
			return;
		}
		
		timer7.command_times = 10;
		YG_DJI_yaw_control();
		YG_DJI_pitch_control();
		YG_DJI_roll_control();

		    // 统一处理关闭条件
    if(lora_data_rx.dji_ronin_follow_mode==3 || lora_data_rx.decode2.midpoint==1) {
        tracking_enable = 0;
    }

	
		if(DJI_SDK_DATA.yaw_speed ==0 && DJI_SDK_DATA.roll_speed ==0 &&  DJI_SDK_DATA.pitch_speed ==0 )
		{
			
			if(pan.yg_on ==1)
			{
				pan.yg_on =0;
					if(tracking_enable)
					External_Device_Control_Command(0x01,0,0,0);
					else
					Camera_Stabilizer_Speed_Control(0,0,0,0x80);	
			}
		}
		else 
		{
			if(tracking_enable){
				YG_DJI_yaw_tracking();
				YG_DJI_pitch_tracking();
				YG_DJI_roll_tracking();
			
				if( DJI_SDK_TX.TxFlag == 0 && DJI_SDK_TX.camera_stabilizer_control == 1)
				{
					DJI_SDK_TX.camera_stabilizer_control = 0;
					External_Device_Control_Command(0x01,DJI_SDK_DATA.pitch_speed,DJI_SDK_DATA.roll_speed,DJI_SDK_DATA.yaw_speed);
					
					if( focus_record_data_change == 1)focus_record_data_change = 0;
				}
					pan.yg_on =1;
				}
			else{
				YG_DJI_yaw_control();
				YG_DJI_pitch_control();
				YG_DJI_roll_control();
				
				if( DJI_SDK_TX.TxFlag == 0 && DJI_SDK_TX.camera_stabilizer_control == 1 ){
					DJI_SDK_TX.camera_stabilizer_control = 0;
					Camera_Stabilizer_Speed_Control(DJI_SDK_DATA.yaw_speed,DJI_SDK_DATA.roll_speed,DJI_SDK_DATA.pitch_speed,0x80);
					
					if( focus_record_data_change == 1)focus_record_data_change = 0;
					}
					if(tracking_enable)
					{
						return;
					}	
						pan.yg_on =1;
			}

}



	//跟焦器控制
	{	//跟焦器值变化判断
		unsigned short positionTmp = 0;
		// positionTmp = (float)((float)lora_data_rx.decode.focus/(float)0xFF)*0xFFF;
		positionTmp = lora_data_rx.decode.focus_H << 8;
		positionTmp |= lora_data_rx.decode.focus;
		//unsigned short tmp = 0;
		//tmp = lora_data_rx.decode.focus_H << 8;
		//tmp |= lora_data_rx.decode.focus;
		//tmp = tmp>>4;
		//positionTmp = (float)((float)tmp/(float)0xFF)*0xFFF;
		if( Check_v_AD_chuange_focus(positionTmp,focus_record_data) && lanc_cntl_cam_flag ==0 )
		{
			focus_record_data = positionTmp;
			focus_record_data_change = 1;
			foucus_moto_time_start_flag=1;							//add by hwz 20230322
		}
		else if( (lora_data_rx.ad_val.zoom  < 0x70 )&& lanc_cntl_cam_flag ==0)  //逆时针
		{
			
			zoom_record_data_change = 1;
		//	focus_record_data=DJI_SDK_DATA.follow_focus_position;
			focus_record_data_change = 0;
			zoom_focus_dir_flag =1;
		//	chuange_flag =0;
		//	focus_sync_flag =0;		
			DJI_SDK_DATA.follow_focus_syschronous_movement_lock=0;
		}
		else  if( (lora_data_rx.ad_val.zoom  > 0x88)&& lanc_cntl_cam_flag ==0)  //顺时针
		{
			zoom_record_data_change = 1;
		//	focus_record_data=DJI_SDK_DATA.follow_focus_position;
			focus_record_data_change = 0;
			zoom_focus_dir_flag =2;
			//chuange_flag = 0;
			//focus_sync_flag =0;		
			DJI_SDK_DATA.follow_focus_syschronous_movement_lock=0;
		}
		else if( (lora_data_rx.ad_val.zoom  > 0x70) &&(lora_data_rx.ad_val.zoom  < 0x88)&& lanc_cntl_cam_flag ==0)
		{
				if( DJI_SDK_DATA.follow_focus_syschronous_movement_state == 0 )
				{
					zoom_record_data_change =0;
				}
		}
			
	}
	if( DJI_SDK_DATA.follow_focus_syschronous_movement_state == 0 )
	{
		if( /*DJI_SDK_TX.TxFlag == 0 &&*/ timer7.camera_stabilizer_follow_focus_control == 1 ){
			DJI_Follow_Focus_control(0);
			timer7.camera_stabilizer_follow_focus_control = 0;
		}
	}

}

void DJI_Camera_Stabilizer_Set_Cmd(unsigned char cmd)
{
//	DJI_SDK_TX.CommandReady = 1;
	unsigned long icont=0;
	
	if(cmd == 1){	//设置预置点
		Camera_Stabilizer_Information(0x01);	// 获取姿态角,同步的时候用姿态角
		if( DJI_SDK_DATA.follow_focus_calibration_status == 0x03){	//跟焦器已校准
			Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);	// 跟焦器位置获取
		}
	}else if(cmd == 2){	// 获取相机状态
	//	 DJI_SDK_DATA.camera_rec_state = 0xFF;		// 暂时不需要等待,发送指令后收到数据直接进行录制或停止	
//		  
		if( cam_rec_status_flag == 0 ){
			cam_rec_status_flag=1;
			//DJI_SDK_DATA.camera_rec_state = 1;
			Camera_Stabilizer_Camera_Control(0x0003);
			lora_data_tx.key.REC_led = 0;

		}else{
		//	DJI_SDK_DATA.camera_rec_state = 0;
			Camera_Stabilizer_Camera_Control(0x0004);
			lora_data_tx.key.REC_led = 1;
			cam_rec_status_flag=0;
		}
		DJI_SDK_DATA.camera_rec_state = 0xFF;	
		for(icont=0;icont<0xFFFF;icont++);
		for(icont=0;icont<0xFFFF;icont++);
		Camera_Stabilizer_Get_Camera_State(0x01);
		/*icont=0;
		while(1)
		{
			icont++;
			if(icont>0x3FFFFF) break;
			if(DJI_SDK_DATA.camera_rec_state==0x02)
				{
						lora_data_tx.key.REC_led = 1;
						break;
				}
				else if(DJI_SDK_DATA.camera_rec_state==0x00)
				{
					if(frist_time_rec_flag ==1)
				  {
							frist_time_rec_flag=0xff;
						lora_data_tx.key.REC_led = 1;
						break;
					}
					else
					{
						lora_data_tx.key.REC_led = 0;
						break;
					}
					
				}
		}*/
	}else if(cmd == 3){	// 回中
		Camera_Stabilizer_Back_In_The_Middle_And_Selfie(0xFE,0x01);
	}else if(cmd == 4){	// 拍照
		Camera_Stabilizer_Camera_Control(0x0001);
	}else if(cmd == 5){	// 中心对焦开启
		DJI_SDK_DATA.camera_center_focus_state = 1;
		Camera_Stabilizer_Camera_Control(0x0005);		//开启
	}else if(cmd == 6){	// 中心对焦关闭
		DJI_SDK_DATA.camera_center_focus_state = 0;
		Camera_Stabilizer_Camera_Control(0x000B);		//关闭
	}else if(cmd == 7){	// 电机休眠
		if( DJI_SDK_DATA.motor_dormancy_state == 0){
			DJI_SDK_DATA.motor_dormancy_state = 1;
			Camera_Stabilizer_Set_User_Preferences(0x23,1,0x01);	
		}else{
			DJI_SDK_DATA.motor_dormancy_state = 0;
			Camera_Stabilizer_Set_User_Preferences(0x23,1,0x00);	
		}
		lora_data_tx.decode.camera_stabilizer_dormancy_led = DJI_SDK_DATA.motor_dormancy_state;
	}
	else if(cmd == 8){		//跟随模式切换
		//Camera_Stabilizer_track_mode_switch(0x03);
		Camera_Stabilizer_Set_User_Preferences(0x00,1,0x01);	
	}else if(cmd == 9){
		Camera_Stabilizer_Set_User_Preferences(0x00,1,0x00);	
	}else if(cmd == 10){
		Camera_Stabilizer_Set_User_Preferences(0x00,1,0x02);	
		//Camera_Stabilizer_Back_In_The_Middle_And_Selfie(0x03,0x00);
	}else if(cmd == 11){
		Camera_Stabilizer_track_mode_switch(0x03);
	}
	else{
	}
	
}

void DJI_Camera_Stabilizer_Set(void)
{
	unsigned char cmd = 0;
	
	if( /*(lora_data_rx.is_set_PLEFT && run_stucture.set_left_flag) ||*/ (lora_data_rx.key.is_set_PA && run_stucture.set_p1_flag) )
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 1;
		DJI_SDK_DATA.set_follow_focus_point_num = 1;
	}
	if( (DJI_SDK_DATA.set_point_num == 1 && (DJI_SDK_DATA.three_axis_point.p1_set_flag == 0)) 
		|| (DJI_SDK_DATA.set_follow_focus_point_num == 1 && DJI_SDK_DATA.follow_focus_point.p1_set_flag == 0) ) 
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 1;
		DJI_SDK_DATA.set_follow_focus_point_num = 1;
	}
	
	if( lora_data_rx.key.is_set_PB && run_stucture.set_p2_flag )
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 2;
		DJI_SDK_DATA.set_follow_focus_point_num = 2;
	}
	if( (DJI_SDK_DATA.set_point_num == 2 && (DJI_SDK_DATA.three_axis_point.p2_set_flag == 0)) 
		|| (DJI_SDK_DATA.set_follow_focus_point_num == 2 && DJI_SDK_DATA.follow_focus_point.p2_set_flag == 0) ) 
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 2;
		DJI_SDK_DATA.set_follow_focus_point_num = 2;
	}
	
	if(lora_data_rx.key.is_set_PC && run_stucture.set_p3_flag )
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 3;
		DJI_SDK_DATA.set_follow_focus_point_num = 3;
	}
	if( (DJI_SDK_DATA.set_point_num == 3 && (DJI_SDK_DATA.three_axis_point.p3_set_flag == 0)) 
		|| (DJI_SDK_DATA.set_follow_focus_point_num == 3 && DJI_SDK_DATA.follow_focus_point.p3_set_flag == 0) ) 
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 3;
		DJI_SDK_DATA.set_follow_focus_point_num = 3;
	}
	
	if( /*(lora_data_rx.is_set_PRIGHT && run_stucture.set_right_flag) ||*/ (lora_data_rx.key.is_set_PD && run_stucture.set_p4_flag) )
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 4;
		DJI_SDK_DATA.set_follow_focus_point_num = 4;
	}
	if( (DJI_SDK_DATA.set_point_num == 4 && (DJI_SDK_DATA.three_axis_point.p4_set_flag == 0)) 
		|| (DJI_SDK_DATA.set_follow_focus_point_num == 4 && DJI_SDK_DATA.follow_focus_point.p4_set_flag == 0) ) 
	{
		cmd = 1;
		DJI_SDK_DATA.set_point_num = 4;
		DJI_SDK_DATA.set_follow_focus_point_num = 4;
	}
	
	if( cmd == 1 && DJI_SDK_DATA.follow_focus_calibration_status == 0x03)
	{
	}else{	//跟焦器为校准,取消点设置
		DJI_SDK_DATA.set_follow_focus_point_num = 0;
	}
	
	if( lora_data_rx.is_reset_PLEFT )
	{
		DJI_SDK_DATA.three_axis_point.p1_set_flag = 0;
		DJI_SDK_DATA.follow_focus_point.p1_set_flag = 0;
	}
	if(lora_data_rx.key.is_reset_PB)
	{
		DJI_SDK_DATA.three_axis_point.p2_set_flag = 0;
		DJI_SDK_DATA.follow_focus_point.p2_set_flag = 0;
	}
	if(lora_data_rx.key.is_reset_PC)
	{
		DJI_SDK_DATA.three_axis_point.p3_set_flag = 0;
		DJI_SDK_DATA.follow_focus_point.p3_set_flag = 0;
	}
	if( lora_data_rx.is_reset_PRIGHT )
	{
		DJI_SDK_DATA.three_axis_point.p4_set_flag = 0;
		DJI_SDK_DATA.follow_focus_point.p4_set_flag = 0;
	}
	
	if(lora_data_rx.decode2.REC == 1)
	{
		cmd = 2;
	}else{
		lora_data_tx.decode.REC = 0;
	}
	
	if( lora_data_rx.decode2.midpoint )
	{
		cmd = 3;
	}else{
		lora_data_tx.decode.midpoint = 0;
	}
	
	if( lora_data_rx.camera_take_picture )
	{
		cmd = 4;
		lora_data_tx.decode.camera_take_picture = 1;
	}else{
		lora_data_tx.decode.camera_take_picture = 0;
	}
	
	if( lora_data_rx.camera_autofocus )
	{
		cmd = 5;
	}
	else
	{
		if( DJI_SDK_DATA.camera_center_focus_state == 1)
		{
			cmd = 6;
		}
	}
	
	if( lora_data_rx.camera_stabilizer_dormancy )
	{
		cmd = 7;
		lora_data_tx.decode.camera_stabilizer_dormancy = 1;
	}else{
		lora_data_tx.decode.camera_stabilizer_dormancy = 0;
	}
	
	if( lora_data_rx.dji_ronin_follow_mode == 1){
		if( DJI_SDK_DATA.dji_ronin_follow_mode != 1)cmd = 8;
		DJI_SDK_DATA.dji_ronin_follow_mode = 1;
	}else if( lora_data_rx.dji_ronin_follow_mode == 2){
		if( DJI_SDK_DATA.dji_ronin_follow_mode != 2)cmd = 9;
		DJI_SDK_DATA.dji_ronin_follow_mode = 2;
	}else if( lora_data_rx.dji_ronin_follow_mode == 3){
		if( DJI_SDK_DATA.dji_ronin_follow_mode != 3)cmd = 10;
		DJI_SDK_DATA.dji_ronin_follow_mode = 3;
	}
	
		if( lora_data_rx.decode2.tracking )
	{
		cmd=11;
		tracking_enable=1;
		lora_data_tx.decode.tracking = 1;
	}else{
		lora_data_tx.decode.tracking = 0;
	}
	
	YG_DJI_iris_control();
	
	//只触发一个功能
	DJI_Camera_Stabilizer_Set_Cmd(cmd);
}

// 大疆稳定器同步移动
unsigned short get_follow_focus_position_error = 0;
void follow_focus_synchronous_alone_point_switch(void);
void DJI_Camera_Stabilizer_Synchronous_Movement(unsigned int time)
{
	
	if( DJI_SDK_DATA.follow_focus_one_move_state == 1){	//跟焦器自己同步运动
		DJI_SDK_DATA.go_point_time = 8;	//单位0.1s
		DJI_SDK_DATA.follow_focus_one_move_state = 2;
		
		get_follow_focus_position_error = 0;
	}
	if( DJI_SDK_DATA.follow_focus_one_move_state == 2){	//切换点
		DJI_SDK_DATA.follow_focus_one_move_tick = DJI_SDK_DATA.tick;
		DJI_SDK_DATA.follow_focus_one_move_state = 4;
	}
	if( DJI_SDK_DATA.follow_focus_one_move_state == 3){	//不用切换点
		DJI_SDK_DATA.follow_focus_one_move_tick = DJI_SDK_DATA.tick;
		while(DJI_SDK_TX.TxFlag){};
		Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);	// 跟焦器位置获取
		DJI_SDK_DATA.follow_focus_syschronous_movement_state = 1;
		
		DJI_SDK_DATA.follow_focus_one_move_state = 4;
	}
	
	if( DJI_SDK_DATA.follow_focus_one_move_state == 4)
	{
		if( DJI_SDK_DATA.tick - DJI_SDK_DATA.follow_focus_one_move_tick > 200 )
		{
			if( DJI_SDK_DATA.follow_focus_syschronous_movement_state != 0x10 )
			{	//为获取到位置
				get_follow_focus_position_error++;
				DJI_SDK_DATA.follow_focus_one_move_state = 3;
			}
			else
			{
				DJI_SDK_DATA.follow_focus_one_move_state = 5;
			}
			if( get_follow_focus_position_error > 8 )
			{
				get_follow_focus_position_error = 0;
				DJI_SDK_DATA.follow_focus_one_move_state = 6;
			}
			DJI_SDK_DATA.follow_focus_one_move_tick = DJI_SDK_DATA.tick;
		}
	}
	
	if( DJI_SDK_DATA.follow_focus_one_move_state == 5)
	{
		if( DJI_SDK_DATA.tick - DJI_SDK_DATA.follow_focus_one_move_tick > 2000 )	//超时处理
		{
			DJI_SDK_DATA.follow_focus_one_move_tick = DJI_SDK_DATA.tick;
			DJI_SDK_DATA.follow_focus_one_move_state = 6;
		}
		if( DJI_SDK_DATA.follow_focus_syschronous_movement_state == 0 )
		{
			DJI_SDK_DATA.follow_focus_one_move_tick = DJI_SDK_DATA.tick;
			DJI_SDK_DATA.follow_focus_one_move_state = 6;
		}
	}
	
	if( DJI_SDK_DATA.follow_focus_one_move_state == 6 )
	{
		DJI_SDK_DATA.follow_focus_one_move_state = 0;
	}
	
	if( DJI_SDK_DATA.syschronous_movement_state != 0x01 )
	{
		return;
	}
	
	if( DJI_SDK_TX.TxFlag != 0){
		return;
	}
	
	CAN_ClearFlag(CAN1,CAN_FLAG_LEC);
	
	if(lora_data_rx.key.syn_flag == 1){	//同步开关
		unsigned char sendTime = 1;
		DJI_SDK_DATA.syschronous_movement_state = 0x02;
		Camera_Stabilizer_Speed_Control(0,0,0,0x08); //停止
		
		//稳定器三轴同步运行
		camera_stabilizer_sys_run_package_command();
		
//		//稳定器跟焦器同步运行
//		if( DJI_SDK_DATA.go_p1_flag == 1 ){
//			for( ; sendTime > 0 ; sendTime-- )
//			//Camera_Stabilizer_Position_Control( DJI_SDK_DATA.three_axis_point.yaw_point.p1 ,DJI_SDK_DATA.three_axis_point.roll_point.p1,DJI_SDK_DATA.three_axis_point.pitch_point.p1,0x01, time);
//			
//			//跟焦器点
//			DJI_SDK_DATA.follow_focus_syschronous_movement_target_position = DJI_SDK_DATA.follow_focus_point.p1;
//			
//		}
//		else if( DJI_SDK_DATA.go_p2_flag == 1 ){
//			for( ; sendTime > 0 ; sendTime-- )
//			//Camera_Stabilizer_Position_Control( DJI_SDK_DATA.three_axis_point.yaw_point.p2 ,DJI_SDK_DATA.three_axis_point.roll_point.p2,DJI_SDK_DATA.three_axis_point.pitch_point.p2,0x01, time);
//			
//			//跟焦器点
//			//DJI_SDK_DATA.follow_focus_syschronous_movement_target_position = DJI_SDK_DATA.follow_focus_point.p2;		//del by hwz 因为只有AB点
//			DJI_SDK_DATA.go_p2_flag =0;				//add by hwz 因为只有AB点
//		}
//		else if( DJI_SDK_DATA.go_p3_flag == 1 ){
//			//Camera_Stabilizer_Position_Control( DJI_SDK_DATA.three_axis_point.yaw_point.p3 ,DJI_SDK_DATA.three_axis_point.roll_point.p3,DJI_SDK_DATA.three_axis_point.pitch_point.p3,0x01, time);
//			
//			//跟焦器点
//			DJI_SDK_DATA.follow_focus_syschronous_movement_target_position = DJI_SDK_DATA.follow_focus_point.p3;
//		}
//		else if( DJI_SDK_DATA.go_p4_flag == 1 ){
//			//Camera_Stabilizer_Position_Control( DJI_SDK_DATA.three_axis_point.yaw_point.p4 ,DJI_SDK_DATA.three_axis_point.roll_point.p4,DJI_SDK_DATA.three_axis_point.pitch_point.p4,0x01, time);
//			
//			//跟焦器点
//			DJI_SDK_DATA.follow_focus_syschronous_movement_target_position = DJI_SDK_DATA.follow_focus_point.p4;
//		}
//		DJI_SDK_DATA.go_p1_flag = 0;
//		DJI_SDK_DATA.go_p2_flag = 0;
//		DJI_SDK_DATA.go_p3_flag = 0;
//		DJI_SDK_DATA.go_p4_flag = 0;
//		
//		// 获取跟焦器位置信息,采用间隔发送位置控制来进行跟焦器同步
//		// Camera_Stabilizer_Follow_Focus_Motor_Control(0x01,0x00,0x02,DJI_SDK_DATA.go_follow_focus_position);
//		while(DJI_SDK_TX.TxFlag){};
//		Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);	// 跟焦器位置获取
//		DJI_SDK_DATA.follow_focus_syschronous_movement_state = 1;
//		DJI_SDK_DATA.follow_focus_one_move_state = 3;
//		while(DJI_SDK_TX.TxFlag){};
////		Camera_Stabilizer_Get_Follow_Focus_Motor_Position(0x15,0x00);	
////		while(DJI_SDK_TX.TxFlag){};			//等待发送完成
//		//	记录同步前电位器的值,同步后电位器的值变化很大才解锁
//		{
//			unsigned short positionTmp = 0;
//			// positionTmp = (float)((float)lora_data_rx.decode.focus/(float)0xFF)*0xFFF;
//			positionTmp = lora_data_rx.decode.focus_H << 8;
//			positionTmp |= lora_data_rx.decode.focus;
//			DJI_SDK_DATA.follow_focus_syschronous_movement_lock_position = positionTmp;
//		}
		
		//	计算跟焦器下发数据间隔时间范围 50 ms ~ 60 ms
//		{
//			if(dolly.lead)	//看谁是主轴,0~4095
//			{
//				//dolly.RX_V
//				DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value = (float)((float)dolly.RX_V/(float)0xFFF)*10 + 50;
//			}
//			if(pan.lead)	//看谁是主轴,0~0xff
//			{
//				//pan.RX_V
//				DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value = (float)((float)pan.RX_V/(float)0xFF)*10 + 50;
//			}
//			if(titl.lead)	//看谁是主轴,0~0xff
//			{
//				//titl.RX_V
//				DJI_SDK_DATA.follow_focus_syschronous_movement_interval_value = (float)((float)titl.RX_V/(float)0xFF)*10 + 50;
//			}
//		}
		
	}
//	else{
//		DJI_SDK_DATA.syschronous_movement_state = 0;
//	}
}

// 大疆稳定器同步移动结束,标志位清除
void DJI_Camera_Stabilizer_Synchronous_Movement_Over( unsigned char cmd )
{	
	DJI_SDK_DATA.syschronous_movement_state = 0xFF;
	DJI_SDK_DATA.follow_focus_one_move_state = 0;
	
	if( cmd == 0)	DJI_SDK_DATA.follow_focus_syschronous_movement_lock = 1;
	else DJI_SDK_DATA.follow_focus_syschronous_movement_lock = 0;
	
}

// 大疆稳定器同步运动控制
void DJI_Camera_Stabilizer_Synchronous_Movement_Control(void)
{
	
	if( lora_data_rx.key.syn_flag == 0){	//同步开关
		DJI_Camera_Stabilizer_Synchronous_Movement_Over(1);
	}
	
	//稳定器同步控制
	DJI_Camera_Stabilizer_Synchronous_Movement( DJI_SDK_DATA.go_point_time );
	//同步结束标志位清除
	if( DJI_SDK_DATA.syschronous_movement_state == 0xFF ){
		DJI_SDK_DATA.syschronous_movement_state = 0;

		// DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;	// 跟焦器同步运行标志位
		// DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 0;	// 稳定器三轴分段式同步
	}
}

////////////////////////////////////////////////////////
//稳定器三轴同步
unsigned char camera_stabilizer_sys_run_interval_time = 240;	//不能大于255
void camera_stabilizer_sys_run_package_command(void)
{
	//稳定器同步运行按最大运行时间分批发送
	unsigned int time_tmp = DJI_SDK_DATA.go_point_time;
	
	memset(&DJI_SDK_DATA.camera_stabilizer_sys_run_package,0,sizeof(DJI_SDK_DATA.camera_stabilizer_sys_run_package));
	
	if( time_tmp !=0 )
	{
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.surplus_time = time_tmp % camera_stabilizer_sys_run_interval_time;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.package_amount = time_tmp / camera_stabilizer_sys_run_interval_time;
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.surplus_time != 0 ){
		}else{
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.package_amount !=0 )DJI_SDK_DATA.camera_stabilizer_sys_run_package.package_amount--;
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.surplus_time = camera_stabilizer_sys_run_interval_time;
		}
	}
	if( DJI_SDK_DATA.go_p1_flag == 1 ){
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle = DJI_SDK_DATA.three_axis_point.pitch_point.p1;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle = DJI_SDK_DATA.three_axis_point.roll_point.p1;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle = DJI_SDK_DATA.three_axis_point.yaw_point.p1;
	}else if( DJI_SDK_DATA.go_p2_flag == 1 ){
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle = DJI_SDK_DATA.three_axis_point.pitch_point.p2;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle = DJI_SDK_DATA.three_axis_point.roll_point.p2;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle = DJI_SDK_DATA.three_axis_point.yaw_point.p2;
	}else if( DJI_SDK_DATA.go_p3_flag == 1 ){
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle = DJI_SDK_DATA.three_axis_point.pitch_point.p3;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle = DJI_SDK_DATA.three_axis_point.roll_point.p3;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle = DJI_SDK_DATA.three_axis_point.yaw_point.p3;
	}else if( DJI_SDK_DATA.go_p4_flag == 1 ){
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle = DJI_SDK_DATA.three_axis_point.pitch_point.p4;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle = DJI_SDK_DATA.three_axis_point.roll_point.p4;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle = DJI_SDK_DATA.three_axis_point.yaw_point.p4;
	}
	DJI_SDK_DATA.camera_stabilizer_sys_run_package.all_time = time_tmp;
	DJI_SDK_DATA.camera_stabilizer_sys_run_package.tick = 0;
	if(DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 0)DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 2;
	//稳定器三轴当前位置获取
	Camera_Stabilizer_Information(0x01);
}
////////////////////////////////////////////////////////
void camera_stabilizer_sys_run_package_handle(void)
{
	DJI_SDK_DATA.camera_stabilizer_sys_run_package.tick++;
	
	if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 3){
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.package = 0;
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.package_amount == 0){
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 4;
		}else{
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 5;
		}
	}
	
	if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 4 ){
		Camera_Stabilizer_Position_Control( DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle, 
																				DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle, 
																				DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle, 
																				0x01, DJI_SDK_DATA.camera_stabilizer_sys_run_package.surplus_time);
		
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 0;
	}
	
	if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 5 ){
		unsigned char time = 0;
		float yaw_tmp = 0,roll_tmp = 0,pitch_tmp = 0;
		
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 6;
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_tick = DJI_SDK_DATA.camera_stabilizer_sys_run_package.tick;
		
		//计算步进角度
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.package >= DJI_SDK_DATA.camera_stabilizer_sys_run_package.package_amount){
			time = DJI_SDK_DATA.camera_stabilizer_sys_run_package.surplus_time;
			yaw_tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.yaw * time;
			roll_tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.roll * time;
			pitch_tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.pitch * time;
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 0;
		}else{
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.package++;
			time = camera_stabilizer_sys_run_interval_time;
			yaw_tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.yaw * time;
			roll_tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.roll * time;
			pitch_tmp = DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_position.pitch * time;
		}
		DJI_SDK_DATA.camera_stabilizer_sys_run_package.interval_tim = time;
		
		//yaw 当前目标角度
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction == 1){	// 减
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle -= yaw_tmp;
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle <= (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle ){
				DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle;
			}
		}
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.yaw_direction == 2){ // 加
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle += yaw_tmp;
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle >= (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle ){
				DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle;
			}
		}
		//roll 当前目标角度
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction == 1){	// 减
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle -= roll_tmp;
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle <= (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle ){
				DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle;
			}
		}
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.roll_direction == 2){ // 加
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle += roll_tmp;
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle >= (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle ){
				DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle;
			}
		}
		//pitch 当前目标角度
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction == 1){	// 减
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle -= pitch_tmp;
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle <= (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle ){
				DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle;
			}
		}
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.direction.pitch_direction == 2){ // 加
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle += pitch_tmp;
			if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle >= (float)DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle ){
				DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle;
			}
		}
		
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 0){
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.yaw_angle;
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.roll_angle;
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle = DJI_SDK_DATA.camera_stabilizer_sys_run_package.target_position.pitch_angle;
		}
		
		Camera_Stabilizer_Position_Control( (short)DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.yaw_angle,
																				(short)DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.roll_angle,
																				(short)DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_position.pitch_angle, 0x01, time);
		
	}

	if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.state == 6 ){
		if( DJI_SDK_DATA.camera_stabilizer_sys_run_package.tick - DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_tick >= ( ( camera_stabilizer_sys_run_interval_time*100 ) ) ){
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.now_tick = DJI_SDK_DATA.camera_stabilizer_sys_run_package.tick;
			DJI_SDK_DATA.camera_stabilizer_sys_run_package.state = 5;
		}
	}
	
}

//	END

