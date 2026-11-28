#ifndef VOFA_H
#define VOFA_H

#include "vofa.h"
#include "usart.h"

struct Frame sine_frame={
	.fdata={0},
	.tail={0x00,0x00,0x80,0x7f}
};

void Send_vofa_4(float data_1,float data_2,float data_3,float data_4)
{
	sine_frame.fdata[0]=data_1;
	sine_frame.fdata[1]=data_2;
	sine_frame.fdata[2]=data_3;
	sine_frame.fdata[3]=data_4;
	
	HAL_UART_Transmit(&huart1,(uint8_t*)&sine_frame,sizeof(struct Frame),100);//将数据发到vofa上
	
}

void Send_vofa_2(float data_1,float data_2)
{
	
	sine_frame.fdata[0]=data_1;
	sine_frame.fdata[1]=data_2;
	
	HAL_UART_Transmit(&huart1,(uint8_t*)&sine_frame,sizeof(struct Frame),100);//将数据发到vofa上
	
}

void Send_vofa_6(float data_1,float data_2,float data_3,float data_4,float data_5,float data_6)
{
	sine_frame.fdata[0]=data_1;
	sine_frame.fdata[1]=data_2;
	sine_frame.fdata[2]=data_3;
	sine_frame.fdata[3]=data_4;
	sine_frame.fdata[4]=data_5;
	sine_frame.fdata[5]=data_6;
	
	HAL_UART_Transmit(&huart1,(uint8_t*)&sine_frame,sizeof(struct Frame),100);//将数据发到vofa上
	
}


#endif
