#include "usart.h"
#include "string.h"
#include "message_hand.h"

extern uint8_t flag_delay;               //任务执行过程中置1中断数据处理
uint8_t flag_start,flag_color;           //红方为1
extern uint8_t  find_ID;

extern uint8_t flag_uart;
extern uint8_t flag_uart_2;

#define  SQUARE_A       0x03
#define  SQUARE_B       0x04
#define  SQUARE_C       0x05
#define  SQUARE_D       0x08

#define  RING_RED       0x07
#define  RING_BLUE      0x02

#define  BALL_YELLOW    0x01
#define  BALL_RED       0x06
#define  BALL_BLUE      0x00


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)//串口接收中断
{
	if(huart==&huart6)
	{	
		if(rx_data_uart6[0]==0xAA&&rx_data_uart6[1]==0xBB)
		{
			memcpy(&distance,&rx_data_uart6[2],2);   //激光测距数据
		
			memcpy(&ray[0],&rx_data_uart6[4],2);
			memcpy(&ray[1],&rx_data_uart6[6],2);
			memcpy(&ray[2],&rx_data_uart6[8],2);
			memcpy(&ray[3],&rx_data_uart6[10],2);
			memcpy(&ray[4],&rx_data_uart6[12],2);
			memcpy(&ray[5],&rx_data_uart6[14],2);
			memcpy(&ray[6],&rx_data_uart6[16],2);
			memcpy(&ray[7],&rx_data_uart6[18],2);//八路灰度数据
			
			flag_start=rx_data_uart6[70]>>1;
			flag_color=rx_data_uart6[70]&0x01;
			
			if(flag_uart_2==0)
			{
				body[2].x=0;
				body[2].y=0;
				
			}
			
			else
			{
				body[2].x=(rx_data_uart6[31]<<8)|rx_data_uart6[30];
				body[2].y=(rx_data_uart6[33]<<8)|rx_data_uart6[32];
					
				body[2].ID=(rx_data_uart6[39]<<8)|rx_data_uart6[38];
				
				switch(body[2].ID)
				{
					case 0x02: {find_ID=1;break;}
					case 0x00: {find_ID=2;break;}
					case 0x03: {find_ID=3;break;}
					case 0x01: {find_ID=4;break;}
				}
		  }
		}
		
		HAL_UARTEx_ReceiveToIdle_DMA(&huart6,rx_data_uart6,71);	
	}
	
	if(huart==&huart1)
	{	
		
		if(flag_uart&&flag_delay==0)
		{
			camora_data_cal();
		}
		else
		{
			memset(rx_data_uart1,0,80);
			body[0].x=0;
			body[0].y=0;
			body[0].ID=-1;
		}
		
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,rx_data_uart1,80);
	}
}

void camora_data_cal()
{
	
	uint8_t cam_rx_buff[80];
	memcpy(cam_rx_buff,rx_data_uart1,80);
	if(cam_rx_buff[0]==0xAA&&cam_rx_buff[1]==0xCA&&cam_rx_buff[2]==0xAC&&cam_rx_buff[3]==0xBB)
	{
		switch(cam_rx_buff[4])
		{
			case 0x12:
			{
				
				body[0].x=(cam_rx_buff[11]<<8)|cam_rx_buff[10];
				body[0].y=(cam_rx_buff[13]<<8)|cam_rx_buff[12];
				body[0].ID=(cam_rx_buff[19]<<8)|cam_rx_buff[18];
				memcpy(&body[0].score,&cam_rx_buff[20],4);
				switch(body[0].ID)
			 {
				case SQUARE_A:    {body[0].find_ID=1;break;}                  //字母A
				case SQUARE_B:    {body[0].find_ID=2;break;}									//字母B
				case SQUARE_C:    {body[0].find_ID=3;break;}									//字母C
				case SQUARE_D:    {body[0].find_ID=4;break;}									//字母D
				
				case RING_BLUE:   {body[0].find_ID=5;break;}									//蓝环
				case RING_RED:    {body[0].find_ID=6;break;}									//红环
				
				case BALL_YELLOW: {body[0].find_ID=7;break;}								  //黄球
				case BALL_RED:    {body[0].find_ID=8;break;}									//红球
				case BALL_BLUE:   {body[0].find_ID=9;break;}									//蓝球
				
			 }
				
				break;
			}
			case 0x20:
			{
				
				
				break;
			}
			case 0x2E:
			{
				
				break;
			}
		}
	}
	
}


















