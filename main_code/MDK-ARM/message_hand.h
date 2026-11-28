#ifndef __MESSAGE_HAND_
#define __MESSAGE_HAND_

#include "Struct.h"
#include "configs.h"

int16_t distance;
uint8_t rx_data_uart6[71];          //串口6缓冲区用于接收遥控数据
uint8_t rx_data_uart1[80];           //串口1缓冲区用于接收相机数据
uint16_t ray[8];
extern remote_datas remote_data;//存储遥控器信息
extern camora_data body[3];

void camora_data_cal();


#endif