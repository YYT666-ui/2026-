#ifndef CHASSIS_CODE_TASK_
#define CHASSIS_CODE_TASK_

#include "Struct.h"
#include "configs.h"

#define motor_0_speed_kp    	  	3.5
#define motor_0_speed_ki    	 	  0.005
#define motor_0_speed_kd   	 		  0.00

#define motor_1_speed_kp    		  3.5
#define motor_1_speed_ki     		  0.005
#define motor_1_speed_kd     		  0.00

#define motor_2_speed_kp      		3.5
#define motor_2_speed_ki      		0.005
#define motor_2_speed_kd      		0.00

#define motor_3_speed_kp      		3.5
#define motor_3_speed_ki      		0.005
#define motor_3_speed_kd      		0.00

#define omega_position_kp      		350.0
#define omega_position_ki      		0.00
#define omega_position_kd      		0.00

#define chassis_position_X_kp     700.0
#define chassis_position_X_ki     0.00
#define chassis_position_X_kd     0.00

#define chassis_position_Y_kp     700.0
#define chassis_position_Y_ki     0.00
#define chassis_position_Y_kd     0.00

#define SPEED_MAX_OUT             9000
#define SPEED_MAX_IOUT            2000

#define CHASSIS_VZ_MAX_OUT        450

#define CHASSIS_POS_MAX_OUT       115000

#define X ((360.0/8192.0)/19.2)  //减速比，编码器

extern Chassis_data chassis_data;
extern imu_datas_t imu_data;
extern uint8_t rx_data_uart6[71];         //串口6缓冲区用于接收遥控数据
extern uint8_t rx_data_uart1[80];          //串口6缓冲区用于接收相机数据
extern motor_data Wheel_3508[4];					//存储3508电机相关信息
extern remote_datas remote_data;					//存储遥控器信息
extern uint16_t ray[8];                   //灰度传感器原始数据
extern camora_data body[3];
extern uint8_t  flag_catch;

uint8_t Car_Position_Set(float pos_x,float pos_y,uint8_t time_out,float speed);

void ray_updata();
extern void camora_data_cal();


#endif

