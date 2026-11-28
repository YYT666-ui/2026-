#ifndef LED_TASK_H
#define LED_TASK_H

#include "cmsis_os.h"
#include "main.h"
#include "configs.h"
#include "bullet_measure.h"
#include "bsp_laser.h"
#include "led_task.h"
#define LED_R_H() HAL_GPIO_WritePin(LED_R_GPIO_Port,LED_R_Pin,GPIO_PIN_SET)
#define LED_R_L() HAL_GPIO_WritePin(LED_R_GPIO_Port,LED_R_Pin,GPIO_PIN_RESET)
#define LED_G_H() HAL_GPIO_WritePin(LED_G_GPIO_Port,LED_G_Pin,GPIO_PIN_SET)
#define LED_G_L() HAL_GPIO_WritePin(LED_G_GPIO_Port,LED_G_Pin,GPIO_PIN_RESET)
#define LED_B_H() HAL_GPIO_WritePin(LED_B_GPIO_Port,LED_B_Pin,GPIO_PIN_SET)
#define LED_B_L() HAL_GPIO_WritePin(LED_B_GPIO_Port,LED_B_Pin,GPIO_PIN_RESET)

#define DEVICE_TIMEOUT_LIMIT		15  		//外设通信超时计数值

//读取外设状态（宏版本）
#define __DEVICE_STATE_READ(id)		((device_state_flag & (1 << (id))) ? DEVICE_NORMAL : DEVICE_DISORDER)

//条件编译：限制DEVICE_TIMEOUT_LIMIT的取值范围，超出范围会强制报错
#if DEVICE_TIMEOUT_LIMIT > 50
	#error "DEVICE_TIMEOUT_LIMIT is too big!"
#elif DEVICE_TIMEOUT_LIMIT < 3
	#error "DEVICE_TIMEOUT_LIMIT is too small!"
#endif

//外设编号名称格式：通信方式_设备类型(_所属机构)；全大写
//注意：其中的编号数值与该外设在状态变量中所占的标志位一一对应，务必严格确保其数值的准确性！
typedef enum
{
		CHASSIS_CAN										= 0,	//NUC，USB通信方式
		UART_RC										= 1,	//遥控器接收机，DBUS(UART)通信方式
		MOTOR_LIMIT_3508					= 2,	//图传链路，UART通信方式
		DM_PITCH_MOTOR						= 3,	//底盘C板，CAN通信方式
		YAW_MOTOR_6020            = 4,	//云台MG5010电机，CAN通信方式
		SMAL_GIMBAL           		= 5,	//云台GM6020电机，CAN通信方式
		SHOOT_FRIC_3508_1    			= 6,	//发射机构M2006电机，CAN通信方式
		SHOOT_FRIC_3508_2     		= 7,	//发射机构M3508电机，CAN通信方式
}device_id;

//外设状态
typedef enum{
		DEVICE_DISORDER			= 0,	//设备（通信）异常
		DEVICE_NORMAL				= 1,	//设备（通信）正常
}device_state;

extern uint16_t device_state_flag;
extern uint8_t lost_count[16];


device_state Device_State_Read(device_id id);
void Device_State_Update(void);
void LED_State_Update(void);

void led_shining(uint8_t led,uint8_t led_state);
void led_task(void const * argument);


#endif





