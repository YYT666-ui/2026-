#include "math.h"
#include "vofa.h"
#include "Chassis_Code.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "usart.h"
#include "move_ctrl.h"
#include "pid.h"
#include "tim.h"
#include "Gimbal_Code.h"


uint8_t flag_pos_clear=2;            //等于1的时候归零位移，然后将其置为0，任务结束后置为2
int16_t step=0;                      //核心状态机规划变量
uint8_t flag_move_chassis=1;         //在拨球时底盘不动

void chassis_vz_control();                            //角度闭环
void motor_3508_calculation(motor_data *motor_data);  //电机数据解算
void Chassis_pid_Init();                              //pid初始化
void get_yaw_angle();                                 //获取陀螺仪角度


pid_type_def wheel_3508_pid[4];
pid_type_def chassis_vz;

pid_type_def chassis_pos_x;
pid_type_def chassis_pos_y;

extern int16_t move_cnt;
extern camora_data body[3];

uint16_t pos_cnt;
uint8_t  ray_ch[8];
uint8_t  flag_vz=1;                      //在立桩处，关闭角度闭环
extern uint8_t flag_send_4340;




extern I2C_HandleTypeDef hi2c2;

HAL_StatusTypeDef HWT101_ResetYaw(I2C_HandleTypeDef *hi2c);//陀螺仪数据清零

HAL_StatusTypeDef HWT101_ConfigAutoBias(I2C_HandleTypeDef *hi2c, uint16_t static_thre, uint16_t static_time);

extern int16_t distance;
extern camora_data body[3];
extern uint8_t flag_start,flag_color;           //红方为1
int16_t start_cnt;


uint16_t cnt;


void chassis_control(void const * argument)
{
	
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,rx_data_uart1,80);//视觉相机接收
	HAL_UARTEx_ReceiveToIdle_DMA(&huart6,rx_data_uart6,71);//与最小系统板串口通信接收
	
	Chassis_pid_Init();
	
	while(DM_4340.error_code==0)//等待4340电机使能
	{
		can_send_4340_Enable();
		osDelay(1);
	}
	
	while(distance==0)
	{
		osDelay(1);
	}
	
	__HAL_TIM_SET_PRESCALER(&htim4,5); 
	__HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3,4000);	
	osDelay(300);                                  	
  __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3,0);//蜂鸣器提示音

  can_send_4340_Position(22.8,100); 
	
	while(start_cnt<1000)
	{
		if(flag_start==1)
		{
			start_cnt++;
		}
		else start_cnt=0;
		osDelay(1);
	}

	 HWT101_ResetYaw(&hi2c2);
	
	__HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3,4000);	
	osDelay(200);                                  	
  __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3,0);//蜂鸣器提示音

	
	while(1)
	{
		  	
		for(uint8_t i=0;i<4;i++)
		{
			motor_3508_calculation(&Wheel_3508[i]);
		}
		
		get_yaw_angle();
	
		if(flag_vz==1)
		{
			chassis_vz_control();	
		}
	
		
	 if(flag_color==1)
	 {
			move_step_Red();
	 }
	 else
	 {
		 move_step_Blue();
	 }
	 
	 if(flag_start==0)
	 {
		 chassis_data.vx=0;
		 chassis_data.vy=0;
		 chassis_data.vz=0;
	 }
	 
	 
   move_Resolving();
	 
		
	 PID_calc(&wheel_3508_pid[0],Wheel_3508[0].speed_rpm,Wheel_3508[0].speed_set_rpm);
   PID_calc(&wheel_3508_pid[1],Wheel_3508[1].speed_rpm,Wheel_3508[1].speed_set_rpm);
	 PID_calc(&wheel_3508_pid[2],Wheel_3508[2].speed_rpm,Wheel_3508[2].speed_set_rpm);
   PID_calc(&wheel_3508_pid[3],Wheel_3508[3].speed_rpm,Wheel_3508[3].speed_set_rpm);
		
	
	 if(flag_move_chassis==1)
	 {
		 Wheel_3508[0].send_current=wheel_3508_pid[0].out;
		 Wheel_3508[1].send_current=wheel_3508_pid[1].out;
		 Wheel_3508[2].send_current=wheel_3508_pid[2].out;
		 Wheel_3508[3].send_current=wheel_3508_pid[3].out;	
	 }
	 else
	 {
		 Wheel_3508[0].send_current=0;
		 Wheel_3508[1].send_current=0;
		 Wheel_3508[2].send_current=0;
		 Wheel_3508[3].send_current=0;	
	 }
		
		SendMotorCMD(Wheel_3508[0].send_current,Wheel_3508[1].send_current,Wheel_3508[2].send_current,Wheel_3508[3].send_current);
		
		vTaskDelay(1);
	 

    if(flag_send_4340)
		{
			can_send_4340_Position(DM_4340.angle_set,150);

			vTaskDelay(1);	
		}
		
	}
	
}

void ray_updata()
{
	if     (ray[0]>0&&ray[0]<1000) 	    ray_ch[0]=0;
	else if(ray[0]>1000)                ray_ch[0]=1;
	
	if     (ray[1]>0&&ray[1]<1000) 	    ray_ch[1]=0;
	else if(ray[0]>1000)     						ray_ch[1]=1;
	
	
  if     (ray[2]>0&&ray[2]<1000) 	    ray_ch[2]=0;
	else if(ray[0]>1000)   							ray_ch[2]=1;

	
	if     (ray[3]>0&&ray[3]<1000) 	  	ray_ch[3]=0;
	else if(ray[0]>1000)     						ray_ch[3]=1;
	
	
	if     (ray[4]>0&&ray[4]<1000) 	  	ray_ch[4]=0;
	else if(ray[0]>1000)     						ray_ch[4]=1;


	if     (ray[5]>0&&ray[5]<1000) 	  	ray_ch[5]=0;
	else if(ray[0]>1000)    						ray_ch[5]=1;
	

	if     (ray[6]>0&&ray[6]<1000) 	    ray_ch[6]=0;
	else if(ray[0]>1000)     						ray_ch[6]=1;
	
	
	if     (ray[7]>0&&ray[7]<1000) 	    ray_ch[7]=0;
	else if(ray[0]>1000)     						ray_ch[7]=1;
	
}

void motor_3508_calculation(motor_data *motor_data)
{					
		if(fabs((float)(motor_data->motor_angle-motor_data->last_ecd))<4096.0)
		{
				motor_data->total_angle+=(motor_data->motor_angle-motor_data->last_ecd)*X;
		}
		else if((motor_data->motor_angle-motor_data->last_ecd)>4096.0)
		{
				motor_data->total_angle+=(motor_data->motor_angle-motor_data->last_ecd)*X;
				motor_data->total_angle-=(360.0/19.2);
		}
		else if((motor_data->motor_angle-motor_data->last_ecd)<-4096.0)
		{
				motor_data->total_angle+=(motor_data->motor_angle-motor_data->last_ecd)*X;
				motor_data->total_angle+=(360.0/19.2);
		}				 
		
		motor_data->last_ecd=motor_data->motor_angle;
}


/* 定义相关寄存器地址 */
#define REG_KEY     0x69    // 解锁寄存器
#define REG_CALIYAW 0x76    // Yaw归零寄存器

/**
 * @brief 将 HWT101 的 Yaw 轴角度置为 0
 * @param hi2c I2C 句柄指针
 * @retval HAL_StatusTypeDef 状态结果
 */
HAL_StatusTypeDef HWT101_ResetYaw(I2C_HandleTypeDef *hi2c)
{
    HAL_StatusTypeDef status;
    
    // --- 第一步：解锁传感器 (写操作必须) ---
    // HWT101 要求往 KEY 寄存器依次写入 0xB5 和 0x88 才能解锁
    uint8_t unlock_seq[2] = {0xB5, 0x88};
    
    // 向 0x69 寄存器连续写入两个字节
    status = HAL_I2C_Mem_Write(hi2c, 0x50<<1, REG_KEY, I2C_MEMADD_SIZE_8BIT, unlock_seq, 2, 100);
    
    if (status != HAL_OK) {
        return status; // 如果解锁失败，直接返回错误
    }

    // --- 第二步：执行 Yaw 归零 ---
    // 向 0x76 寄存器写入 0x0000 (低字节0x00, 高字节0x00)
    uint8_t reset_cmd[2] = {0x00, 0x00}; 
    
    // 注意：HWT101 数据格式是低位在前(LSB First)
    status = HAL_I2C_Mem_Write(hi2c,  0x50<<1, REG_CALIYAW, I2C_MEMADD_SIZE_8BIT, reset_cmd, 2, 100);

    return status;
}

void get_yaw_angle()
{
	uint8_t rx_data[2];
	int16_t yaw;
	
	HAL_I2C_Mem_Read_DMA(&hi2c2,0x50<<1,0x3F,I2C_MEMADD_SIZE_8BIT,rx_data,2);
		
	yaw = (int16_t)((rx_data[1] << 8) | rx_data[0]);
		
	imu_data.yaw = (float)yaw / 32768.0f * 180.0f;
}



void chassis_vz_control()
{
	if(fabs(chassis_data.target_yaw-imu_data.yaw)<180)
	{
		PID_calc(&chassis_vz,imu_data.yaw,chassis_data.target_yaw);
	}
	else
	{
		if(chassis_data.target_yaw<-150)
		{
			PID_calc(&chassis_vz,imu_data.yaw,chassis_data.target_yaw+360.0);
		}
		else if(chassis_data.target_yaw>150)
		{
			PID_calc(&chassis_vz,imu_data.yaw,chassis_data.target_yaw-360.0);
		}

	}
	chassis_data.vz=-chassis_vz.out;
}


void move_Init()
{
	for(uint8_t i=0;i<4;i++)
	{
		Wheel_3508[i].total_angle=0;
		Wheel_3508[i].last_ecd=Wheel_3508[i].motor_angle;
	}
}

uint8_t Car_Position_Set(float pos_x,float pos_y,uint8_t time_out,float speed)
{
	
	if(flag_pos_clear==1)
	{
		move_Init();
		flag_pos_clear=0;
	}
	
	if(flag_pos_clear==0)
	{
		
	 float smooth=0.03;
		
	 PID_calc(&chassis_pos_x,chassis_data.now_x,pos_x);
   PID_calc(&chassis_pos_y,chassis_data.now_y,pos_y);
		
	 float target_vx = chassis_pos_x.out*speed;
	 float target_vy = chassis_pos_y.out*speed;
	
	 chassis_data.vx += (target_vx - chassis_data.vx) * smooth;
	 chassis_data.vy += (target_vy - chassis_data.vy) * smooth; //斜坡函数，速度缓变
	}
	
	if(fabs(chassis_data.now_x-pos_x)<2.0&&fabs(chassis_data.now_y-pos_y)<2.0)
	{
		pos_cnt++;		
	}
	else
	{
		pos_cnt=0;
	}
	
	if(pos_cnt>=time_out)
	{
		flag_pos_clear=2;
		chassis_data.vx=0;
	  chassis_data.vy=0;
		pos_cnt=0;
		return 1;
	}
	else
	{
		return 0;
	}
		
}

void Chassis_pid_Init()
{
	float PID_0[3]={motor_0_speed_kp,motor_0_speed_ki,motor_0_speed_kd};
	float PID_1[3]={motor_1_speed_kp,motor_1_speed_ki,motor_1_speed_kd};
	float PID_2[3]={motor_2_speed_kp,motor_2_speed_ki,motor_2_speed_kd};
	float PID_3[3]={motor_3_speed_kp,motor_3_speed_ki,motor_3_speed_kd};
	float PID_4[3]={omega_position_kp,omega_position_ki,omega_position_kd};
	
	float PID_5[3]={chassis_position_X_kp,chassis_position_X_ki,chassis_position_X_kd};
	float PID_6[3]={chassis_position_Y_kp,chassis_position_Y_ki,chassis_position_Y_kd};
	
  PID_init(&wheel_3508_pid[0],PID_DELTA,PID_0,SPEED_MAX_OUT,SPEED_MAX_IOUT);
	PID_init(&wheel_3508_pid[1],PID_DELTA,PID_1,SPEED_MAX_OUT,SPEED_MAX_IOUT);
	PID_init(&wheel_3508_pid[2],PID_DELTA,PID_2,SPEED_MAX_OUT,SPEED_MAX_IOUT);
	PID_init(&wheel_3508_pid[3],PID_DELTA,PID_3,SPEED_MAX_OUT,SPEED_MAX_IOUT);
	
	PID_init(&chassis_vz,PID_POSITION,PID_4,CHASSIS_VZ_MAX_OUT,0);
	
	PID_init(&chassis_pos_x,PID_POSITION,PID_5,CHASSIS_POS_MAX_OUT,0);
	PID_init(&chassis_pos_y,PID_POSITION,PID_6,CHASSIS_POS_MAX_OUT,0);
}

/* 寄存器地址宏定义 */
#define REG_KEY         0x69    // 解锁寄存器
#define REG_GSTATICTHRE 0x4E    // 静止阈值
#define REG_GSTATICTIME 0x4F    // 稳定时间

/**
 * @brief 配置 HWT101 的自动零偏获取参数
 * @param hi2c I2C 句柄指针
 * @param static_thre 静止阈值 (建议范围: 20~100)
 * @param static_time 稳定时间(ms) (建议范围: 50~500)
 * @retval HAL_StatusTypeDef 状态结果
 */
HAL_StatusTypeDef HWT101_ConfigAutoBias(I2C_HandleTypeDef *hi2c, uint16_t static_thre, uint16_t static_time)
{
    HAL_StatusTypeDef status;
    
    // --- 第一步：解锁传感器 (写操作必须) ---
    uint8_t unlock_seq[2] = {0xB5, 0x88};
    status = HAL_I2C_Mem_Write(hi2c, 0x50<<1, REG_KEY, I2C_MEMADD_SIZE_8BIT, unlock_seq, 2, 100);
    if (status != HAL_OK) return status; // 解锁失败直接返回

    // --- 第二步：写入静止阈值 (GSTATICTHRE) ---
    // HWT101 是 16位寄存器，低位在前，高位在后
    uint8_t thre_buf[2] = {
        (uint8_t)(static_thre & 0xFF),        // 低8位
        (uint8_t)((static_thre >> 8) & 0xFF)  // 高8位
    };
    status = HAL_I2C_Mem_Write(hi2c, 0x50<<1, REG_GSTATICTHRE, I2C_MEMADD_SIZE_8BIT, thre_buf, 2, 100);
    if (status != HAL_OK) return status;

    // --- 第三步：写入稳定时间 (GSTATICTIME) ---
    uint8_t time_buf[2] = {
        (uint8_t)(static_time & 0xFF),        // 低8位
        (uint8_t)((static_time >> 8) & 0xFF)  // 高8位
    };
    status = HAL_I2C_Mem_Write(hi2c, 0x50<<1, REG_GSTATICTIME, I2C_MEMADD_SIZE_8BIT, time_buf, 2, 100);

    return status;
}






