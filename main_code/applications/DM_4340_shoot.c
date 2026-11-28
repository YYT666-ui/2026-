#include "DM_4340_shoot.h"
#include "configs.h"
#include "bsp_can.h"
#include "can_solve.h"
#include "string.h"
#include "pid.h"

extern CAN_HandleTypeDef hcan1;
pid_type_def DM_4340_shoot_pid_s;
pid_type_def DM_4340_shoot_pid_p;

#define DM_PID_KP_S  35.0f
#define DM_PID_KI_S  0.08f

#define DM_PID_KP_P  0.1f
#define DM_PID_KI_P  0


/*
  一拖四模式下的4340控制
*/

void get_4340_message(motor_data *motor,uint8_t* data)
{
	motor->motor_angle=(data[0] << 8 | data[1]);
//	motor->totol_angle+=(float)(motor->motor_angle-motor->last_ecd)*360.0/8191.0;
	motor->motor_speed = (data[2] << 8 | data[3]);
	motor->motor_current=(data[4] << 8 | data[5]);
					
	motor->current  =(float)motor->motor_current;//电流mA
	motor->speed_rpm=(float)motor->motor_speed/100.0;
	motor->angle    =(float)motor->motor_angle*360/8191.0f;
//	motor->last_ecd=motor->motor_angle;
	
}

void SendCMD_4340()
{
	CAN_TxHeaderTypeDef send_data;
	uint32_t send_mail_box;
	uint8_t data[2];
	
	send_data.StdId = 0x3FE;
	send_data.IDE = CAN_ID_STD;
	send_data.RTR = CAN_RTR_DATA;
	send_data.DLC = 0x02;
	
	data[0] = DM_4340_shoot.send_current   ;
	data[1] = DM_4340_shoot.send_current>>8;
//	data[0] = -1000   ;
//	data[1] = -1000>>8;
	
	HAL_CAN_AddTxMessage(&hcan1, &send_data,data, &send_mail_box);
}

void Shoot_4340_pid_Init()
{
	fp32 PID1[3]={DM_PID_KP_S,DM_PID_KI_S,0.0f};
	fp32 PID2[3]={DM_PID_KP_P,DM_PID_KI_P,0.0f};
	
	PID_init(&DM_4340_shoot_pid_s, PID_POSITION, PID1,12000, 4000);
	PID_init(&DM_4340_shoot_pid_p, PID_POSITION, PID2,   40,   25);
	
	
}