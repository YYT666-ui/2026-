#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "struct.h"
#include "configs.h"
#include "main.h"

void SendMotorCMD(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

void can_filter_init(void);

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

extern motor_data Wheel_3508[4];//存储3508电机相关信息
extern motor_data DM_4340;


#endif
