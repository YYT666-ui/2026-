#include "led_task.h"

//device_state_flag为16位整型，其中的各个二进制位均表示对应外设的状态，1表示通信正常，0表示通信异常
uint16_t device_state_flag = 0x0000;
//lost_timeout的各个字节为对应外设通信断联计数值，达到DEVICE_TIMEOUT_LIMIT时便认为其出现异常
uint8_t lost_count[16] = {DEVICE_TIMEOUT_LIMIT};
uint8_t nomal_led=0;
uint16_t led_cnt=0;
void led_task(void const * argument)
{
	osDelay(4000);
	Hero_gimbal.shoot_package.start_record_if=False;
	Hero_gimbal.shoot_package.interval_set=850;
	Hero_gimbal.shoot_package.next_g_cnt=0;
	Hero_gimbal.shoot_package.auto_shoot_state=AUTO_SHOOT_WAIT;
	Hero_gimbal.shoot_package.clear_if=False;
	Hero_gimbal.shoot_package.shoot_hot_cnt=0;
	Hero_gimbal.plsk_angle_add=0.0f;
    while(1){

				Hero_gimbal.s_gimbal_data.s_gimbal_pitch_imu=Hero_gimbal.s_gimbal_data.true_angle+imu_data.pitch;
				if(PLSK_data.dis>=20.0f){
					Hero_gimbal.s_gimbal_data.measure_pitch=0.0f;
				}
				else{
					Hero_gimbal.s_gimbal_data.measure_pitch=measure_target_pitch_from_matlab(PLSK_data.dis,Hero_gimbal.s_gimbal_data.s_gimbal_pitch_imu)+Hero_gimbal.plsk_angle_add;
				}		
				if(Hero_gimbal.shoot_package.start_record_if==True){
					Hero_gimbal.shoot_package.next_g_cnt++;
					if(Hero_gimbal.shoot_package.next_g_cnt>=Hero_gimbal.shoot_package.interval_set){		
						Hero_gimbal.shoot_package.next_g_cnt=0;
						Hero_gimbal.shoot_package.auto_shoot_state=AUTO_SHOOT_FIRE;	
					}
					else{
						Hero_gimbal.shoot_package.auto_shoot_state=AUTO_SHOOT_WAIT;
					}	
				}
				if(Hero_gimbal.reset_state==CHASSIS_RESET){
					Hero_gimbal.reset_cnt++;
				}
				Device_State_Update();
				if(led_cnt>500){
					LED_State_Update();
					led_cnt=0;
				}
				led_cnt++;
				osDelay(1);
    }
}



/**
  * @brief				读取外设状态（函数版本）
	* @param[in]		id:外设编号
	* @retval				device_state:外设状态，1表示通信正常，0表示通信异常
  */
device_state Device_State_Read(device_id id)
{
		return ((device_state_flag & (1 << (id))) ? DEVICE_NORMAL : DEVICE_DISORDER);
}

/**
  * @brief				外设状态更新
	* @param				none
  * @retval				none
  */
void Device_State_Update(void)
{
		static uint8_t i;
	
		for(i = 0; i < 8; i++)
		{
				if(i==0){
					nomal_led=1;
				}
				if(lost_count[i] < DEVICE_TIMEOUT_LIMIT)
				{
						device_state_flag |= (1 << i);
						lost_count[i]++;
				}
				else{
						device_state_flag &= ~(1 << i);
						nomal_led=0;
				}
		}
}

/**
  * @brief				三色LED状态更新
	* @param				none
  * @retval				none
  */
void LED_State_Update(void)
{
		static uint8_t t = 0;
		uint8_t red_state = 0, green_state = 0, blue_state = 0;		//0：熄灭，1~4：闪烁:1~4次，5：常亮

		//红灯状态设置
		if(__DEVICE_STATE_READ(CHASSIS_CAN) == DEVICE_DISORDER)
			red_state = 1;
		else if(__DEVICE_STATE_READ(UART_RC) == DEVICE_DISORDER)
			red_state = 2;
		else if(__DEVICE_STATE_READ(MOTOR_LIMIT_3508) == DEVICE_DISORDER)
			red_state = 3;
		else if(__DEVICE_STATE_READ(DM_PITCH_MOTOR) == DEVICE_DISORDER)
			red_state = 4;
		
		//绿灯状态设置
		if(__DEVICE_STATE_READ(YAW_MOTOR_6020) == DEVICE_DISORDER)
			green_state = 1;
		else if(__DEVICE_STATE_READ(SMAL_GIMBAL) == DEVICE_DISORDER)
			green_state = 2;
		else if(__DEVICE_STATE_READ(SHOOT_FRIC_3508_1) == DEVICE_DISORDER)
			green_state = 3;
		else if(__DEVICE_STATE_READ(SHOOT_FRIC_3508_2) == DEVICE_DISORDER)
			green_state = 4;
		
		//蓝灯状态设置
//		if(__DEVICE_STATE_READ(USB_NUC) == DEVICE_DISORDER)
//			blue_state = 0;
	
		//LED状态更新
		if(nomal_led==1){
			red_state = 5;
			blue_state = 5;
			green_state = 5;
		}
		switch(t)
		{
				case 0:
				case 2:
				case 4:
				case 6:
						led_shining(1,red_state > t/2);
						led_shining(2,green_state > t/2);
						led_shining(3,blue_state > t/2);
				break;
				
				case 1:
				case 3:
				case 5:
				case 7:
				case 8:
				case 9:
						led_shining(1,red_state == 5);
						led_shining(2,green_state == 5);
						led_shining(3,blue_state == 5);
				break;
				
				default:
				break;
		}
	
		if(++t > 9)
				t = 0;
	
}

void led_shining(uint8_t led,uint8_t led_state)
{
	if(led==1){
		if(led_state==1){
			LED_R_H();
		}
		else if(led_state==0){
			LED_R_L();
		}
	}
	if(led==2){
		if(led_state==1){
			LED_G_H();
		}
		else if(led_state==0){
			LED_G_L();
		}
	}
	if(led==3){
		if(led_state==1){
			LED_B_H();
		}
		else if(led_state==0){
			LED_B_L();
		}
	}

}
