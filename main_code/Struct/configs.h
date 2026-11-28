#ifndef _CONFIGS_H__
#define _CONFIGS_H__

#include "Struct.h"

typedef struct{
	float pitch;
	float yaw;
	float roll;
	float w;
}imu_datas_t;



typedef struct{

	uint8_t mode;
	uint8_t ctrl_mode;
	float vx;
	float vy;
	float vz;
	float target_yaw;
	
	float now_x;
	float now_y;
	
}Chassis_data;




typedef struct 
{
	int16_t motor_angle;
	int16_t motor_speed;
	int16_t last_ecd;
	int16_t send_current;
	uint8_t error_code;
	
  float speed_rpm;
	float speed_set_rpm;
	float angle;
	float angle_set;
	float total_angle;
	
}motor_data;

typedef struct{
	uint8_t left_Y;
	uint8_t left_X;
	uint8_t right_Y;
	uint8_t right_X;
	uint8_t left_key_up;
	uint8_t left_key_lf;
	uint8_t left_key_rg;
	uint8_t left_key_down;
	uint8_t right_key_up;
	uint8_t right_key_lf;
	uint8_t right_key_rg;
	uint8_t right_key_down;
	uint8_t key_select;
	uint8_t key_mode;
	uint8_t key_start;
	uint8_t left_key_up_1;
	uint8_t left_key_up_2;
	uint8_t right_key_down_1;
	uint8_t right_key_down_2;
	
	uint8_t left_key_up_1_last;
	uint8_t left_key_up_2_last;
}remote_datas;


typedef struct 
{
	int16_t x;
	int16_t y;
	int16_t w;
	int16_t h;
	int16_t ID;
	
	float score;
	
	uint8_t find_ID;
	
}camora_data;



























#endif


