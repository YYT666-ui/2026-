#ifndef GIMBAL_CODE_TASK_
#define GIMBAL_CODE_TASK_
#include "configs.h"
#include "pid.h"


void servo_control(float *angle);    //舵机控制
void Emm_V5_Pos_Control(uint8_t dir, uint16_t vel, uint32_t clk);

void can_send_4340_Enable();
void can_send_4340_Position(float angle,float speed);//角度单位°，速度单位°/s

#endif



















