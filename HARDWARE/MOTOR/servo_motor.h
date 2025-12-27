#ifndef __SERVO_MOTOR_H
#define __SERVO_MOTOR_H

#include "sys.h"

#define SERVO_MOTOR_RS485_TX_EN	GPIO_SetBits(GPIOA, GPIO_Pin_1)
#define SERVO_MOTOR_RS485_RX_EN	GPIO_ResetBits(GPIOA, GPIO_Pin_1)
#define TX_interval 100 //发送间隔时间ms
//#define I_MAX 2500      //监测的堵转电流 /mA
#define StepBack 1000  //回退的步数
#define Rx2_Buf_len 64


void uart_init2(uint32_t baudrate);
void motor_alarm_query(void);
void motor_output_enable(void);
void motor_set_speed1(void);
void motor_set_speed2(void);
void motor_save_param(void);
void motor_get_all_param(void);
void motor_modbus_enable(void);
void motor_modbus_dis(void);

typedef struct {
	
	u8 auto_set_limit_point_flag;
	u8 MOTO_Stall_Flag;  //到达限位 
	u8 PointA_or_B_is_down;
	u8 move_to_A_or_B_flag;
	long int record_MOTO_current_Position;
	u8 set_A_OR_D_Point;
	
	u8 chuange_motor_speed_flag;
	u16 old_Power_V;
	
	u16 I_MAX;
	long int MOTO_Position;

} Auto_limit;

extern Auto_limit AutoLimit;


#endif
