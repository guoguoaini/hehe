
#include "addr_entry_device.h"
#include "utlis.h"
#include "usart.h"

ADDR_ENTRY_DATA	device_switch_data;

void Addr_Entry_Device_Data_Copy(unsigned char *Buf,unsigned int len)
{
	
	memcpy( device_switch_data.RxBuf,Buf,len);
	device_switch_data.time = device_switch_data.tick;
	device_switch_data.timeout = 0;
	
	device_switch_data.state = 1;
}

void Addr_Entry_Device_Handle(void)
{
	device_switch_data.tick++;
	
	if( device_switch_data.state == 1)		//收到数据
	{
		
		if( device_switch_data.tick - device_switch_data.time > 5 || device_switch_data.time > device_switch_data.tick ){
			device_switch_data.time = device_switch_data.tick;
			
			device_switch_data.state = 2;
		}
		
	}
	
	if( device_switch_data.state == 2 ){
		
		if( device_switch_data.tick - device_switch_data.time > 5 || device_switch_data.time > device_switch_data.tick ){
			
			{
				unsigned char pos = 0;
				unsigned char head1 = 0, head2 = 0;
				unsigned char cmd = 0;
				head1 = device_switch_data.RxBuf[pos++];
				head2 = device_switch_data.RxBuf[pos++];
				
				if( head1 ==0xA4 && head2 == 0xA4 )
				{
					unsigned char passwd[2] = {0};
					
					passwd[0] = device_switch_data.RxBuf[pos++];
					passwd[1] = device_switch_data.RxBuf[pos++];
					
					data_decryption(device_switch_data.RxBuf+pos,3,passwd,2);
					
					cmd = device_switch_data.RxBuf[pos++];
					
					// A4  A4  PAD1	 PAD2	 CMD  DATA  DATA  END(A4)
					switch ( cmd ){
					
						case 0xB1:{
							unsigned char addr1 = 0;
							unsigned char addr2 = 0;
							unsigned char end = 0;
							
							addr1 = device_switch_data.RxBuf[pos++];
							addr2 = device_switch_data.RxBuf[pos++];
							end = device_switch_data.RxBuf[pos++];
							
							if( end != 0xA4 )break;
							
							addr1 = addr1;
							gAddr = addr2;	//	修改设备地址
							
						}break;
						
						default:break;
					}
				}
			}
			
			device_switch_data.state = 3;
		}
	}
	
	if( device_switch_data.state == 3){
		if( device_switch_data.tick - device_switch_data.time > 1000 || device_switch_data.time > device_switch_data.tick ){
			device_switch_data.time = device_switch_data.tick;
			
			device_switch_data.timeout++;
			
			if( device_switch_data.timeout >= 4){	//4秒中没收到数据,把地址切回0x01
				device_switch_data.state = 4;
			}
			
		}
	}
	
	if( device_switch_data.state == 4){
		
		if( device_switch_data.tick - device_switch_data.time > 10 || device_switch_data.time > device_switch_data.tick ){
			
			gAddr = 0x01;
			
			device_switch_data.state = 0xFF;
		}
		
	}
	
}






