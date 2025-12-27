#ifndef __STEPPER_MOTOR_FOLLOW_FOCUS_H
#define __STEPPER_MOTOR_FOLLOW_FOCUS_H

#include "sys.h"
#include "delay.h"

typedef struct rx_data
{
    unsigned char head; //0xAF
    unsigned char addr; //0x01
    unsigned char dlen; //数据长度
	
	struct{
		unsigned char connect :1 ;
		unsigned char start_find_limit_point :1 ;
		unsigned char end_find_limit_point :1 ;
		unsigned char limit_A_set :1 ;
		unsigned char limit_B_set :1 ;
		unsigned char tmp :3 ;
		
		unsigned char B;
	}limit;
	
	unsigned char check;
}rx_data_struct;
extern rx_data_struct rx_motor_data;

typedef struct tx_data
{
    unsigned char head; //0xAF
    unsigned char addr; //0x01
    unsigned char dlen; //数据长度
	
	struct{
		unsigned char connect :1 ;
		unsigned char start_find_limit_point :1 ;
		unsigned char end_find_limit_point :1 ;
		unsigned char limit_A_set :1 ;
		unsigned char limit_B_set :1 ;
		unsigned char tmp :3 ;
		
		unsigned char A;
	}limit;
	
	unsigned char check;
}tx_data_struct;
extern tx_data_struct tx_motor_data;
/******************************************************************************/
typedef struct state
{
	unsigned int tick;
	
	struct
	{
		unsigned int tick;
		unsigned char sign;
	}connect;
	
	struct
	{
		unsigned int tick;
		unsigned char state;
	}send;
	
	unsigned char rx_buf[64];
	unsigned char tx_buf[64];
	
}usart_state_struct;
extern usart_state_struct usart_state;
/******************************************************************************/
typedef struct stepper_motor_control
{
	unsigned int tick;
	
	struct
	{
		unsigned char limit_A_set :1 ;
		unsigned char limit_B_set :1 ;
		unsigned char limit_point_set_over :1 ;
		unsigned char find_point :1 ;
		unsigned char tmp :1 ;
	}sign;
	
	struct
	{
		unsigned int limit_tick;
		unsigned char state;
		unsigned char motor_dirction;
		unsigned char limit_A_set;
		unsigned char limit_B_set;
		unsigned char motor_ready;
		unsigned char limit_point_ready;
	}limit;
	
}stepper_motor_control_struct;
extern stepper_motor_control_struct stepper_motor_control_data;

/******************************************************************************/
/////////////////////////////////////////////////////////////////
void strpper_motor_follow_Focus_data_init(void);
unsigned char send_data(void);
void rx_handle(void);
void stepper_motor_control_hanedle(void);
/////////////////////////////////////////////////////////////////

#endif
