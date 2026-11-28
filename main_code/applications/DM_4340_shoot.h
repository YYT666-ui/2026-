#ifndef _DM_4340_H_
#define _DM_4340_H_
#include "configs.h"


void get_4340_message(motor_data *motor,uint8_t* data);
void SendCMD_4340();
void Shoot_4340_pid_Init();



#endif