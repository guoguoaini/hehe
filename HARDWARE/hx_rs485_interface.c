
#include "hx_rs485_interface.h"
#include "control.h"
#include "lora.h"

void control_protocol_handle(unsigned char len,unsigned char CmdSet,unsigned char CmdId,const void * d,unsigned char check)
{
	unsigned char *data = (unsigned char *)d;
	unsigned char ret[2] = {0xFF,0xFF};
	unsigned char pos = 0;
	unsigned char check_tmp = 0;
	
	switch(CmdSet)
	{
		case 0x0E:{
			
			switch(CmdId)
			{
				case 0x01:{
					
					unsigned short int dolly_limit_value = 0;
					unsigned char pan_limit_value = 0;
					unsigned char titl_limit_value = 0;
					unsigned char tower_or_roll_limit_value = 0;
					unsigned char zoom_limit_value = 0;
					
					dolly_limit_value = (*(data+pos++)<<8);
					dolly_limit_value |= (*(data+pos++));
					pan_limit_value = (*(data+pos++));
					titl_limit_value = (*(data+pos++));
					tower_or_roll_limit_value = (*(data+pos++));
					zoom_limit_value = (*(data+pos++));
					
					////////////////////////////////////////////
					dolly.RX_V = dolly_limit_value;
					pan.RX_V = pan_limit_value;
					titl.RX_V = titl_limit_value;
					tower.RX_V = tower_or_roll_limit_value;
					Record_data.v_zoom  = zoom_limit_value;
					////////////////////////////////////////////
					
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
				
				case 0x02:{
					
					char dolly_control = 0;
					char pan_control = 0;
					char titl_control = 0;
					char tower_or_roll_control = 0;
					char zoom_control = 0;
					
					dolly_control = (char)(*(data+pos++));
					pan_control = (char)(*(data+pos++));
					titl_control = (char)(*(data+pos++));
					tower_or_roll_control = (char)(*(data+pos++));
					zoom_control = (char)(*(data+pos++));
					
					ret[0] = 0x40;ret[1] = 0x00;
					if( dolly_control > 100 || dolly_control < ((char)-100) )break;
					if( pan_control > 100 || pan_control < ((char)-100) )break;
					if( titl_control > 100 || titl_control < ((char)-100) )break;
					if( tower_or_roll_control > 100 || tower_or_roll_control < ((char)-100) )break;
					if( zoom_control > 100 || zoom_control < ((char)-100) )break;
					
					//////////////////////////////////////
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x03:{
					unsigned char lan_focus_control = 0;
					unsigned char lan_iris_control = 0;
					
					lan_focus_control = (*(data+pos++));
					lan_iris_control = (*(data+pos++));
					
					//////////////////////////////////////
					if( lan_focus_control == 1 ){}
					else if( lan_focus_control == 2 ){}
					else;

					if( lan_iris_control == 1 ){}
					else if( lan_iris_control == 2 ){}
					else;
					//////////////////////////////////////
						
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x04:{
					unsigned char rs422_focus_control = 0;
					unsigned char rs422_iris_control = 0;
					
					rs422_focus_control = (*(data+pos++));
					rs422_iris_control = (*(data+pos++));
					
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x05:{
					unsigned short int follow_focus_control = 0;
					unsigned char follow_focus_automatic_calibration = 0;
					
					follow_focus_control = (*(data+pos++)<<8);
					follow_focus_control |= (*(data+pos++));
					follow_focus_automatic_calibration = (*(data+pos++));
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x06:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
				
				case 0x07:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x08:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x09:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x0A:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x0B:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				case 0x0C:{
					//////////////////////////////////////
					
					//////////////////////////////////////
					ret[0] = 0x90;ret[1] = 0x00;
				}break;
					
				default:break;
			}
		}break;
		default:break;
	}
	
}



