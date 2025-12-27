
#ifndef __HX_RS485_INTERFACE_H
#define __HX_RS485_INTERFACE_H

#include "utlis.h"

void control_protocol_handle(unsigned char len,unsigned char CmdSet,unsigned char CmdId,const void * d,unsigned char check);

#endif


