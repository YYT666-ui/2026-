#include "pid.h"
#include "math.h"
#include "Chassis_Code.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "usart.h"
#include "stdio.h"
#include "string.h"
#include "filter.h"
#include "move_ctrl.h"
#include "math.h"
#include "tim.h"

float  Car_X=280.0;       //左右轮距
float  Car_Y=340.0;       //前后轮距
#define Wheel_R  37.5       //轮半径
uint8_t flag_send_4340=0;

uint8_t catch_ring_cnt;
uint16_t finf_cnt_last;
uint16_t stop_cnt;

uint8_t find_last;        //立桩处用于判断目标字母数变量，以决定最后是否抓取

extern uint8_t ray_ch[8];
uint8_t flag_ray;                   //用于存储识别到白线的灰度路数
extern uint8_t flag_first;          //此标志位用于对圆盘机处进行操作
extern int16_t distance;

extern Chassis_data chassis_data;
extern motor_data Wheel_3508[4];//存储3508电机相关信息
extern int16_t step;
extern uint8_t flag_pos_clear;
extern void can_send_4340_Position(float angle,float speed);//角度单位°，速度单位°/s
extern pid_type_def chassis_vz;
extern uint8_t flag_move_chassis;

uint8_t  Emm_dir;
uint16_t Emm_speed=100;
uint32_t Emm_clk;

uint8_t flag_delay=0;               //任务执行过程中置1中断数据处理

extern pid_type_def chassis_pos_x;
extern pid_type_def chassis_pos_y;
extern uint8_t  flag_vz;                      //在立桩处，关闭角度闭环


uint16_t find_cnt;
uint8_t  find_num;
uint8_t  target_num[2];
uint8_t  find_ID;
uint8_t  hight_flag;
uint8_t  flag_catch_ring;
uint8_t  flag_catch_square;

uint16_t last_cnt=0;

int16_t move_cnt_f;

uint8_t  find_num_2=0;

uint8_t  flag_uart=0;//决定是否接收相机数据

uint8_t  flag_uart_2=0;//决定是否接收相机数据

extern uint8_t flag_color;  

extern float pwm[6];

int16_t catch_cnt;
int16_t move_cnt;

int16_t debug_cnt;

void pos_control(float x,float y,uint8_t time_out,float speed);//传入期望x位移，期望y位移，超时时间，速度系数等参数
void move_to_line(float vx);                                   //传入期望速度
void line_move(float vy);                                      //传入期望速度,负值为右移
void catch_yellow_ball();
void catch_red_ball();
void move_time(float vx,float vy,int16_t time);
extern void Emm_V5_Pos_Control(uint8_t dir, uint16_t vel, uint32_t clk);
void buzzer_on(uint8_t number);
void move_to_num_red();
void find_target();
extern void move_Init();

uint8_t s;

void move_Resolving()
{
	float k=(Car_X+Car_Y)/2.0;
	
	float j=(2*PI*Wheel_R)/360.0;
	
	float s[4];
	
	s[0]=Wheel_3508[0].total_angle*j;
	s[1]=Wheel_3508[1].total_angle*j;
	s[2]=Wheel_3508[2].total_angle*j;
	s[3]=Wheel_3508[3].total_angle*j;
	
	Wheel_3508[0].speed_set_rpm=(-chassis_data.vy + chassis_data.vx+chassis_data.vz*k)/Wheel_R;
	Wheel_3508[1].speed_set_rpm=(chassis_data.vy - chassis_data.vx+chassis_data.vz*k)/Wheel_R;
	Wheel_3508[2].speed_set_rpm=(chassis_data.vy + chassis_data.vx+chassis_data.vz*k)/Wheel_R;
	Wheel_3508[3].speed_set_rpm=(-chassis_data.vy - chassis_data.vx+chassis_data.vz*k)/Wheel_R;
	
	
	chassis_data.now_x=(s[0]-s[1]+s[2]-s[3])/4.0;
	chassis_data.now_y=(-s[0]+s[1]+s[2]-s[3])/4.0;
}

void move_step_Red()
{
	
	switch(step)
	{
		case 0:                        //整车左移
		{	
			chassis_vz.Kp=25.0;
			move_time(0,78000,1100);
			break;
		}
		
		case 1:                        //整车前进，到位后开启云台任务
		{
		
			if(flag_pos_clear==2)
			{
				flag_first=1;
				flag_pos_clear=1;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,1200);
			}
			if(Car_Position_Set(3560,0,4,2.5))
			{
				step++;
				chassis_pos_x.max_out=50000;
				chassis_pos_y.max_out=50000;
				chassis_vz.Kp=18.0;
			}
			break;
		}
	
		case 2:                       //转向圆盘机
		{
			chassis_vz.Kp=30.0;
			chassis_data.target_yaw=90.0;
			if(fabs(chassis_data.target_yaw-imu_data.yaw)<0.5f)
			{
				step++;
			}
			break;
		}
		
		case 3:                      //找圆盘机白线
		{
			chassis_vz.Kp=18.0;
			move_to_line(30000.0);
			break;
		}
		
		case 4:                      //白线辅助定位
		{
			line_move(18000.0);	
			break;	
		}
		
		case 5:                      //右移至拨球点
		{
			move_time(0,-25000,2000);
			break;
				
		}
		
		case 6:                      //夹爪下降至拨球位置
		{
      flag_first=2;
			pwm[4]=870;
      __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
			step++;
			break;
		}
		
		case 7:                     //后退
		{
      move_time(-12000,0,700);
			break;
		}
		
		case 8:
		{
			flag_move_chassis=0;
			flag_uart=1;
			step++;
			break;
		}
		
		case 9:                                               //拨球任务
		{
			catch_cnt++;
			
			if(catch_cnt==1)
			{
				 Emm_clk=300;
			   Emm_V5_Pos_Control(Emm_dir, Emm_speed, Emm_clk);
			}
			
			if(catch_cnt==6005)
			{
				 Emm_clk=1073;
			   Emm_V5_Pos_Control(Emm_dir, Emm_speed, Emm_clk);
			}
			
			if(catch_cnt<6000)
			{
				catch_yellow_ball();

			}
			
			else if(catch_cnt>=6000&&catch_cnt<6010)
			{
				flag_uart=0;
			}
			
			else if(catch_cnt>=6010&&catch_cnt<12010)
			{
				flag_uart=1;
				catch_red_ball();
			}
			
			else if(catch_cnt>=12010)              //停止接收相机数据
			{
				flag_uart=0;
				catch_cnt=0;
				step++;
			}
			break;
		}
		
		case 10:                                  //夹爪抬高
		{
			move_cnt++;
			pwm[0]=1250;
			pwm[1]=1600;
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);					
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			flag_move_chassis=1;
			Emm_clk=780;
			Emm_V5_Pos_Control(Emm_dir, Emm_speed, Emm_clk);
			osDelay(1);
			if(move_cnt>100)
			{
				step++;
				move_cnt=0;
			}
			break;
		}
		

		case 11:                             //后退
		{
			chassis_vz.Kp=30.0;
			if(flag_pos_clear==2)
			{
				flag_pos_clear=1;
			}
			if(Car_Position_Set(-150,0,4,1.2))
			{
				pwm[0]=1600;
				pwm[1]=1900;
				DM_4340.angle_set=-157.2;
				flag_send_4340=1;
				step++;
			}
			break;
		}
		
		case 12:                       //云台复位，车左移
		{
			pwm[0]=1600;
			pwm[1]=1900;
			pwm[4]=600;
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,1600);					
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,1900);
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
			pos_control(0,1700,3,1.0);
			break;
		}
		
		case 13:                     //找仓库       
		{
			if(distance>150)
			{
				chassis_data.vx=32500;
			}
			else
			{
				chassis_data.vx=0;
				step++;

			}
			break;	
		}
		
		case 14:                   //仓库边缘定位
		{
			if(distance<350)
			{
				chassis_data.vy=-20000;
			}
			else
			{
				chassis_data.vy=0;
				step++;
			}
			break;	
		}
		
		case 15:                  //左移到位
		{
			move_time(0,20000,600);
			break;	
		}
		 
		case 16:                 //前进到位
		{ 
      move_time(15000,0,900);
		  flag_send_4340=0;
			break;
		}
		
		case 17:                 //倒球
		{
			move_cnt++;

			if(move_cnt<1300)
			{
				__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,2100-move_cnt);
			}
				
			if(move_cnt>1300&&move_cnt<3500)
			{
				if(move_cnt%280<140)
				{
					chassis_data.vx=-22000;
				}
				else
				{
					chassis_data.vx=22000;
				}
			}
			if(move_cnt>=3500)
			{
				chassis_data.vx=0;
				__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,2100);
				DM_4340.angle_set=22.8;
				flag_send_4340=1;
				step++;
				move_cnt=0;
			}
			break;
		}
		
		case 18:                //后退
		{
			pos_control(-200,0,3,1.5);
			break;
		}
		
		case 19:               //向后转
		{
			flag_send_4340=0;
			if(imu_data.yaw>=-20)
			{
				chassis_data.target_yaw=-30.1;
			}
			if(imu_data.yaw<-20)
			{
				chassis_data.target_yaw=-90.0;
				if(fabs(chassis_data.target_yaw-imu_data.yaw)<0.5f)
			  {
					step++;  
			  }
			}
			break;
		}
		
		case 20:                 //左移（为了不撞立桩）
		{
			pos_control(0,270,3,1.0);
			break;
		}
		
		case 21:                 //前进
		{
			pos_control(1250,0,3,1.0);
			break;
		}
		
		case 22:                 //右移
		{
			move_time(0,-30000,1000);
			break;
		}

		
		case 23:                 //找台阶
		{
			chassis_vz.Kp=18.0;
			if(distance<200)
			{
				chassis_data.vx=-25000;
			}
			else
			{
				chassis_data.vx=0;
				step=25;
			}
			break;	
		}
		
		case 24:                 //台阶定位
		{
			if(distance<450)
			{
				chassis_data.vy=20000;
			}
			else
			{
				chassis_data.vy=0;
				step++;
			}
			break;	
		}
		
		case 25:                 //右移到一号字母
		{
			finf_cnt_last++;
			flag_uart_2=1;
			move_to_num_red();
			if(distance>400&&finf_cnt_last>5000)
			{
				step=29;
			}
			break;
		}
		
		case 26:                
		{
			move_time(0,-15000,1000);	
			break;
		}
		
		case 27:                 //右移到二号字母
		{		
			move_to_num_red();
			if(distance>400)
			{
				step=29;
			}
			break;
		}
		
		case 28:                //定位
		{
			chassis_vz.Kp=18.0;
			flag_uart_2=0;
			if(distance<400)
			{
				chassis_data.vy=-15000;
			}
			else 
			{
					chassis_data.vy=0;
				  step++;

			}	
			break;
		}
		
		case 29:              //后退
		{
      move_time(-30000,16000,600);	
			move_Init();
			break;
		}
		
		case 30:             //夹爪抬至最高
		{
			if(move_cnt==0)
			{
				flag_first=1;
			}
			move_cnt++;
			if(move_cnt==2500)
			{
				move_cnt=0;
				pwm[5]=1450;		
	     __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				step++;
			}
			break;
		}
		
		case 31:               //前进至合适距离
		{
			if(distance>77)
			{
				pwm[5]=1350;		
	     __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				chassis_data.vx=15000;
			}
			else
			{
				pwm[5]=1500;		
	     __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				chassis_data.vx=0;
				if(flag_uart==0)
			  {
				memset(rx_data_uart1,0,80);
			  body[0].x=0;
			  body[0].y=0;
			  body[0].ID=-1;
				flag_uart=1;
				
			  }
				step++;
			}
			break;
		}
		
		case 32:                 //寻找目标
		{	
      find_target();		
			break;
		}
		
		
		case 33:                
		{
			if(flag_catch_ring==1&&hight_flag==0)//中间高度抓圆环///
			{
				step=36;
			}
			
			else if(flag_catch_ring==1&&hight_flag==1)//最高高度抓圆环///
			{
				step=49;
			}
			
			else if(flag_catch_ring==1&&hight_flag==2)//最低高度抓圆环///
			{
				step=52;
			}
			
			else if(flag_catch_square==1&&hight_flag==0)//中间高度抓物块///
			{
				step=39;
			}
			
			else if(flag_catch_square==1&&hight_flag==1)//最高高度抓物块///
			{
				step=43;
			}
			
			else if(flag_catch_square==1&&hight_flag==2)//最低高度抓物块///
			{
				step=55;
			}
			
			else
			{	
				step++;
			}
			
			break;
		}
		
		case 34:
		{
			move_time(0,12000,600);//移动一小段
			break;
		}
		
		
		case 35:                //回退
		{
			if(distance<350)
			{
				step=32;
			}
			break;
		}
		
		case 36:                   //这里开始抓圆环，先后退   
		{
			flag_catch_ring=0;
			flag_uart=0;
			if(distance<85)
			{
				chassis_data.vx=-20000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=5;
			}
			break;
		}
		
		
		case 37:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		
		
		case 39:
		{
			flag_catch_square=0;
			flag_uart=0;
			if(distance<85)
			{
				chassis_data.vx=-20000;
			}
			else
			{
				chassis_data.vx=0;
				step++;
			}
			break;
		}
		
		
		
		case 40:
		{
			flag_first=3;
			break;
		}
		
		
		case 41:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 42:
		{
			chassis_data.vx=0;
			chassis_data.vy=0;
			break;
		}
		
		case 43:
		{
			move_time(0,-15000,1200);//移动一小段
			break;
		}
		
		case 44:   //抓方块，先后退
		{
			flag_catch_square=0;
			flag_uart=0;
			pwm[5]=1200;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
			if(distance<95)
			{
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				step++;

			}
			break;
		}
		
		case 45:
		{
			move_time(0,15000,1200);//移动一小段
			break;
		}
			
		case 46:
		{
			flag_first=7;
			break;
		}
		
		case 47:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 49:                   //这里开始抓圆环
		{
			flag_catch_ring=0;
			flag_uart=0;
			
			if(distance<95)
			{
				pwm[5]=1300;		
	    __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=8;
			}
			break;
		}
		
		case 50:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 52:
		{
			flag_catch_ring=0;
			flag_uart=0;
			if(distance<80)
			{
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=9;
			}
			break;
		}
		
		case 53:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 55:
		{
			flag_catch_square=0;
			flag_uart=0;
			if(distance<90)
			{
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=10;
			}
			break;
		}
		
		case 56:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 60:
		{
			chassis_data.vx=0;
			chassis_data.vy=0;
			step++;
	    break;
		}
		
		case 61:                              //后退
		{
			if(flag_pos_clear==2)
			{
				flag_pos_clear=1;
			}
			if(Car_Position_Set(-1350,0,4,1.5))
			{
				step++;
			}
			break;
		}
		
		case 62:
		{
      chassis_vz.Kp=40.0;
			if(imu_data.yaw<=20)
			{
				chassis_data.target_yaw=30.1;
			}
			if(imu_data.yaw>20)
			{
				chassis_data.target_yaw=90.0;
				if(fabs(chassis_data.target_yaw-imu_data.yaw)<0.5f)
			  {
					step++;  
					 flag_first=1;
			  }
			}
			break;
		}
		
		case 63:
		{
			 chassis_vz.Kp=18.0;
			 move_time(0,30000,3000);
			 break;
		}
		
		case 64:                //定位
		{
			 chassis_vz.Kp=18.0;
			if(distance<400)
			{
				chassis_data.vy=15000;
			}
			else 
			{
					chassis_data.vy=0;
				  step++;
			}	
			break;
		}
		
		case 65:
		{
			 move_time(0,-12000,1050);
			 break;
		}
		
		case 66:
		{
			if(distance<230)
			{
				chassis_data.vx=-20000;
			}
			else 
			{
//				flag_first=1;
				chassis_data.vx=0;
				step++;
			}	
			break;
		}
		
		case 67:
		{
//			move_cnt++;
//			if(move_cnt>=2500&&move_cnt<=2520) flag_first=11;
			move_cnt++;
			if(move_cnt>=100&&move_cnt<=120) flag_first=11;
			break;
		}
		
		case 68:
		{
			move_cnt=0;
		
			if(distance>155)
			{
				chassis_data.vx=9800;
			}
			else 
			{
				chassis_data.vx=0;
				pwm[1]=1400;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				step++;
			}	
			break;
		}
		
			case 69:
			{
				move_cnt++;
				if(move_cnt>400&&move_cnt<500)
				{
					pwm[5]=1200;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				}
				else if(move_cnt>1000&&move_cnt<1200)
				{
					pwm[1]=1600;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				else if(move_cnt>1500)
				{
					move_cnt=0;
					step++;
				}
				break;
			}
			
		case 70:
		{
			if(distance<230)
			{
				chassis_data.vx=-20000;
			}
			else 
			{
				chassis_data.vx=0;
				step++;
			}	
			break;
		}
		
		case 71:
		{
			move_cnt++;
			if(move_cnt>=5&&move_cnt<=10) flag_first=11;
			break;
		}
		
		case 72:
		{
			move_cnt=0;
			if(distance>155)
			{
				chassis_data.vx=9800;
			}
			else 
			{
				chassis_data.vx=0;
				pwm[1]=1400;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				step++;
			}	
			break;
		}
		
			case 73:
			{
				move_cnt++;
				if(move_cnt>400&&move_cnt<500)
				{
					pwm[5]=1200;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				}
				else if(move_cnt>1000&&move_cnt<1200)
				{
					pwm[1]=1600;
				  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				else if(move_cnt>1800&&catch_ring_cnt==0)
				{
					move_cnt=0;
					catch_ring_cnt=1;
					step=70;
				}
				
				else if(move_cnt>1800&&catch_ring_cnt==1)
				{
					move_cnt=0;
					step++;
				}
				break;
			}
			
			case 74:
			{
				move_time(-20000,-20000,1000);
				break;
			}
			
			case 75:
			{
				pwm[0]=1600;
			  pwm[1]=1900;
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,1600);					
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,1900);
				step++;
				break;
			}
			
			case 76:
			{
				move_time(25000,-10000,1300);
				break;
			}
			
			case 77:
			{
				 pwm[4]=1400;
			   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				 step++;
				 break;
			}
			
			case 78:                         //这里倒完方块
			{
				move_cnt++;
				if(move_cnt<3500)
				{
					if(move_cnt%350<175)
					{
						chassis_data.vx=-28000;
					}
					else
					{
						chassis_data.vx=28000;
					}
				}
				else
				{
					move_cnt=0;
					step++;
					chassis_data.vx=0;
				}
				break;
			}
			
			case 79:
			{
				if(distance<400)
				{
					chassis_data.vy=-15000;
				}
				else 
				{
					flag_first=1;
					chassis_data.vy=0;
					step++;
				}	
				break;
			}
			
			case 80:
			{
				move_time(0,15000,3350);
				break;
			}
			
			case 81:
			{
				move_cnt++;
				DM_4340.angle_set=-157.2;
				flag_send_4340=1;
				
				if(move_cnt>1500)
				{
					move_cnt=0;
					step++;
					flag_send_4340=0;
				}
				break;
			}
			
			case 82:
			{
				if(distance<330)
				{
					chassis_data.vx=-10000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
				}	
				break;
			}
			
			case 83:                         //这里开始进行立桩绕行任务
			{
				last_cnt++;
				flag_uart=1;
				flag_vz=0;
				chassis_data.vz=45;
				chassis_data.vy=-chassis_data.vz*405;
				chassis_data.vx=0;
				pwm[4]=950;
			  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				pwm[5]=1520;
				__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				
				if(body[0].find_ID==target_num[0]||body[0].find_ID==target_num[1]&&body[0].score>0.6)
				{
					if(body[0].x<130&&body[0].x>70)
					{
			      find_last++;
						chassis_data.vx=0;
						chassis_data.vy=0;
						chassis_data.vz=0;
						step++;
					}
			  }
				
				if(last_cnt>2000&&imu_data.yaw>90&&imu_data.yaw<93)
				{
					step=92;
					last_cnt=0;
				}
				
				break;
			}
			
			case 84:
			{
				if(body[0].y<80)
				{
					stop_cnt++;
					chassis_data.vx=9800;
				}
				
				else if(body[0].y>120)
				{
					stop_cnt++;
					chassis_data.vx=-9800;
				}
				
				else
				{
					stop_cnt=0;
					chassis_data.vx=0;
					step++;
				}
				
				if(stop_cnt>1500)
				{
					body[0].find_ID=0;
					body[0].ID=-1;
					stop_cnt=0;
					memset(rx_data_uart1,0,80);
					step=83;
					
				}
				break;
			}
			
			case 85:
			{
				flag_uart=0;
				flag_first=20;
				step++;
				break;
			}
			
			case 87:
			{
				move_time(10000,0,750);
				break;
			}
			
			case 88:
			{
				move_cnt++;
				if(move_cnt<100)
				{
					pwm[5]=1200;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				}
				
				if(move_cnt>600)
				{
					pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
					flag_first=21;
					move_cnt=0;
					step++;
				}	
				break;
			}
			
			case 90:
			{
				move_time(-10000,0,800);
				break;
			}
			
			case 91:
			{
				step=83;
				break;
			}
			
			case 92:
			{
				chassis_data.vx=0;
				chassis_data.vy=0;
				chassis_data.vz=0;
				flag_vz=1;		
				chassis_data.target_yaw=90.0;		
				if(find_last>1)
				{
					DM_4340.angle_set=22.8;
				  flag_send_4340=1;
					step=98;
				}
				else
				{
					pwm[5]=1180;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
					step=93;
				}
				break;
			}
			
			case 93:
			{
				if(distance<410)
				{
					chassis_data.vx=-10000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
				}	
				break;
			}
			
			case 94:
			{
				move_time(0,12000,10);     //抓最后一个物块
				break;
			}
			
			case 95:
			{
				flag_first=88;
				step++;
				break;
			}
			
			case 97:
			{
				if(distance>180)
				{
					DM_4340.angle_set=22.8;
				  flag_send_4340=1;
					chassis_data.vx=20000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
					flag_first=100;
				}	
				break;
			}
			
			case 98:
			{
				if(distance>110)
				{
					chassis_data.vx=20000;
				}
				else 
				{
					chassis_data.vx=0;
					flag_send_4340=0;
					step++;
				}	
				break;
			}
			
			case 99:
			{
				chassis_vz.Kp=18.0;
				if(distance<400)
				{
					chassis_data.vy=-15000;
				}
				else 
				{
					chassis_data.vy=0;
					step++;
				}	
				break;
			}
			
			case 100:
			{
				move_time(0,26000,2000);
				break;
			}
			
			case 101:
			{
				move_cnt++;
				if(move_cnt<1800)
				{
				pwm[4]=1600;
			  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				}
				else
				{
					pwm[4]=800;
			   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
					move_cnt=0;
				 step++;
				}
				break;
			}
			
			case 102:
			{

				if(distance<400)
				{
					chassis_data.vy=-14000;
				}
				else 
				{
					pwm[0]=1600;
			    pwm[1]=1900;
			    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);					
			    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					chassis_data.vy=0;
					step++;
				}	
				break;
			}
			
			case 103:
			{
			  move_time(0,54000,8200);
				break;
			}
			
			case 104:
			{
				move_time(-40000,0,2600);
				pwm[4]=500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,2300);
				break;
			}
	}
}


void pos_control(float x,float y,uint8_t time_out,float speed)
{
	    if(flag_pos_clear==2)
			{
				flag_pos_clear=1;
			}
			if(Car_Position_Set(x,y,time_out,speed))
			{
				step++;
			}
}

void move_to_line(float vx)
{
			ray_updata();
			flag_ray=0;
			for(uint8_t i=0;i<8;i++)
			{
				if(ray_ch[i]==1) 
				{
					if(flag_ray<8)
					{
						 flag_ray++;
					}
				}
			}
			
			if(flag_ray>7)
			{	
				chassis_data.vx=0;
				step++;
			}
			else
			{
				chassis_data.vx=vx;
			}
}

void line_move(float vy)
{
			ray_updata();
			flag_ray=0;
			for(uint8_t i=0;i<8;i++)
			{
				if(ray_ch[i]==1) 
				{
					if(flag_ray<8)
					{
						 flag_ray++;
					}
				}
			}
			if(flag_ray>7)
			{
				chassis_data.vy=vy;
			}
			else if(flag_ray==7)
			{
				chassis_data.vy=0;
				step++;
			}
}



void catch_yellow_ball()
{
	if(body[0].find_ID==7&&body[0].score>0.8)
		{
			pwm[5]=1050;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);

			flag_delay=1;
			osDelay(250);
			
			pwm[5]=1550;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
			
			osDelay(800);
			
			body[0].ID=-1;
			body[0].find_ID=0;
			
			memset(rx_data_uart1,0,80);
			flag_delay=0;
		}
}

void catch_red_ball()
{
	if(body[0].find_ID==8&&body[0].score>0.8)
		{
			pwm[5]=1050;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
			
			flag_delay=1;
			osDelay(250);
      
			pwm[5]=1550;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
			osDelay(800);
			
			body[0].ID=-1;
			body[0].find_ID=0;
			
      memset(rx_data_uart1,0,80);
			flag_delay=0;
		}
}

void catch_blue_ball()
{
	if(body[0].find_ID==9&&body[0].score>0.8)
		{
			pwm[5]=1050;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
			
			flag_delay=1;
			osDelay(250);
      
			pwm[5]=1550;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
			osDelay(800);
			
			body[0].ID=-1;
			body[0].find_ID=0;
			
      memset(rx_data_uart1,0,80);
			flag_delay=0;
		}
}

void move_time(float vx,float vy,int16_t time)
{
	move_cnt++;
	if(move_cnt<time)
	{
		chassis_data.vx=vx;
		chassis_data.vy=vy;
	}
	else
	{
		step++;
		move_cnt=0;
		chassis_data.vx=0;
		chassis_data.vy=0;
	}
}

void move_to_num_red()
{
	  if(distance<247)
		{
			chassis_data.vx=-7200;
		}
		else if(distance>253)
		{
			chassis_data.vx=7200;
		}
		else
		{
			chassis_data.vx=0;
		}
		
		if(body[2].x<90&&body[2].x>20)
		{
			move_cnt++;
			chassis_data.vy=0;
			if(move_cnt>1000)
			{
				buzzer_on(find_ID);
			}
		}
		else
		{
			chassis_data.vy=-17000;
		}
}


void buzzer_on(uint8_t number)
{
	 if(find_cnt<number*400)
	 {
		 find_cnt++;
	 }
	 else
	 {
		 target_num[find_num]=number;
		 find_num++;
		 find_cnt=0;
		 move_cnt=0;
		 step++;
	 }
	 if(find_cnt%400>200)
	 {
		 __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3,4000);	
	 }
	 else
	 {
		  __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3,0);//蜂鸣器提示音
	 }
}

void find_target()
{
	if(body[0].x<105&&body[0].x>85)
	{
	  
		find_num_2++;
		chassis_data.vy=0;
//		move_cnt++;
//    if(move_cnt>1000)
//		{
		  move_cnt=0;
			step++;	
			if(body[0].find_ID==(flag_color+5)&&body[0].score>0.3)
			{
				flag_catch_ring=1;
			}
			
			else if(body[0].find_ID==target_num[0]||body[0].find_ID==target_num[1]&&body[0].score>0.6)
			{
				flag_catch_square=1;
			}
			
			else
			{
				flag_catch_ring=0;
				flag_catch_square=0;
			}
//		}
	  
		}
		else
		{
			chassis_data.vy=10000;
		}
	
	
	  if(chassis_data.now_y<225)//在中间阶梯
		{
			hight_flag=0;
		}
			
		else if(chassis_data.now_y>=225&&chassis_data.now_y<600)//在最高阶梯
		{
			hight_flag=1;
			
		}
		
		else if(chassis_data.now_y>=600&&chassis_data.now_y<950)//在最低阶梯
		{
			hight_flag=2;
			
		}
		
		else
		{
			hight_flag=3;
			step=60;
		}
		
		if(chassis_data.now_y>=160&&chassis_data.now_y<210)
		{
			 pwm[5]=1200;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
		}
		
		if(chassis_data.now_y>=230&&chassis_data.now_y<250)
		{
			  pwm[5]=1500;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
		}
		
		if(chassis_data.now_y>=600&&chassis_data.now_y<620)
		{
			 pwm[5]=1350;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
			
			  pwm[1]=1400;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
		}
		
		if(chassis_data.now_y>=620&&chassis_data.now_y<622)
		{
			 pwm[5]=1500;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
		}
}

void move_step_Blue()
{
	switch(step)
	{
		case 0:                        //整车右移
		{	
			chassis_vz.Kp=25.0;
			move_time(0,-78000,1100);
			break;
		}
		
		case 1:                        //整车前进，到位后开启云台任务
		{
		  chassis_vz.Kp=18.0;
			if(flag_pos_clear==2)
			{
				flag_first=1;
				flag_pos_clear=1;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,1200);
			}
			if(Car_Position_Set(3540,0,3,2.5))
			{
				step++;
				chassis_pos_x.max_out=60000;
				chassis_pos_y.max_out=60000;
				chassis_vz.Kp=18.0;
			}
			break;
		}
	
		case 2:                       //转向圆盘机
		{
			chassis_vz.Kp=30.0;
			chassis_data.target_yaw=-90.0;
			if(fabs(chassis_data.target_yaw-imu_data.yaw)<0.4f)
			{
				step++;
			}
			break;
		}
		
		case 3:                      //向前找圆盘机白线
		{
			chassis_vz.Kp=18.0;
			move_to_line(19000.0);
			break;
		}
		
		case 4:                      //向右白线辅助定位
		{
			line_move(-18000.0);	
			break;	
		}
		
		case 5:                      //左移至拨球点
		{
			move_time(0,25000,2000);
			break;
		}
		
		case 6:                      //夹爪下降至拨球位置
		{
      flag_first=2;
			pwm[4]=870;
      __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
			step++;
			break;
		}
		
		case 7:                     //后退拨球
		{
      move_time(-12000,0,700);
			break;
		}
		
		case 8:                     //底盘失能，开启相机接收
		{
			flag_move_chassis=0;
			flag_uart=1;
			step++;
			break;
		}
		
		case 9:                    //拨球任务
		{
			
			catch_cnt++;
			
			if(catch_cnt==1)
			{
				 Emm_clk=300;
			   Emm_V5_Pos_Control(Emm_dir, Emm_speed, Emm_clk);
			}
			
			if(catch_cnt==6005)
			{
				 Emm_clk=1073;
			   Emm_V5_Pos_Control(Emm_dir, Emm_speed, Emm_clk);
			}
			
			if(catch_cnt<6000)
			{
				catch_yellow_ball();

			}
			
			else if(catch_cnt>=6000&&catch_cnt<6010)
			{
				flag_uart=0;
			}
			
			else if(catch_cnt>=6010&&catch_cnt<12010)
			{
				flag_uart=1;
				catch_blue_ball();
			}
			
			else if(catch_cnt>=12010)              //停止接收相机数据
			{
				flag_uart=0;
				catch_cnt=0;
				step++;
			}
			break;
		}
		
		case 10:                                //夹爪抬高
		{
			move_cnt++;
			pwm[0]=1180;
			pwm[1]=1550;
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);					
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			flag_move_chassis=1;
			Emm_clk=780;
			Emm_V5_Pos_Control(Emm_dir, Emm_speed, Emm_clk);
			osDelay(1);
			if(move_cnt>100)
			{
				step++;
				move_cnt=0;
			}
			break;
		}
		
		case 11:                             //后退，机械臂复位，云台向后转
		{
			chassis_vz.Kp=30.0;
			if(flag_pos_clear==2)
			{
				flag_pos_clear=1;
			}
			if(Car_Position_Set(-150,0,4,1.2))
			{
				pwm[0]=1600;
				pwm[1]=1900;
				DM_4340.angle_set=-157.2;
				flag_send_4340=1;
				step++;
			}
			break;
		}
		
		case 12:                       //车右移，到达仓库附近
		{
			pwm[4]=600;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,600);
			pos_control(0,-1900,3,1.3);
			break;
		}
		
		case 13:                       //前进找仓库       
		{
			if(distance>150)
			{
				chassis_data.vx=32500;
			}
			else
			{
				chassis_data.vx=0;
				flag_send_4340=0;
				step++;
			}
			break;	
		}
		
		case 14:                      //向右仓库边缘定位
		{
			if(distance<380)
			{
				chassis_data.vy=-20000;
			}
			else
			{
				chassis_data.vy=0;
				step++;
			}
			break;	
		}
		
		case 15:                  //左移到位
		{
			move_time(0,20000,1200);
			break;	
		}
		 
		case 16:                 //前进到位，停止发送4340数据
		{ 
      move_time(12000,0,700);
			break;
		}
		
		case 17:                   //倒球
		{
			move_cnt++;

			if(move_cnt<1300)
			{
				__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,2100-move_cnt);
			}
				
			if(move_cnt>1300&&move_cnt<3500)
			{
				if(move_cnt%280<140)
				{
					chassis_data.vx=-22000;
				}
				else
				{
					chassis_data.vx=22000;
				}
			}
			
		
			if(move_cnt>=3500)
			{
				chassis_data.vx=0;
				__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,2100);
				DM_4340.angle_set=22.8;
				flag_send_4340=1;
				step++;
				move_cnt=0;
			}
			break;
		}
		
		case 18:                //后退
		{
			pos_control(-200,0,3,1.5);
			break;
		}
		
		case 19:               //向后转
		{
			flag_send_4340=0;
			if(imu_data.yaw<=20)
			{
				chassis_data.target_yaw=30.1;
			}
			if(imu_data.yaw>20)
			{
				chassis_data.target_yaw=90.0;
				if(fabs(chassis_data.target_yaw-imu_data.yaw)<0.5f)
			  {
					step++;  
			  }
			}
			break;
		}
		
		case 20:                 //左移（为了不撞立桩）
		{
			pos_control(0,270,3,1.2);
			break;
		}
		
		case 21:                 //前进
		{
			pos_control(1150,0,3,1.2);
			break;
		}
		
		case 22:                 //右移
		{
			move_time(0,-32500,1200);
			break;
		}

		
		case 23:                 //找台阶
		{
			chassis_vz.Kp=18.0;
			if(distance<200)
			{
				chassis_data.vx=-25000;
			}
			else
			{
				chassis_data.vx=0;
				step+=2;
			}
			break;	
		}
		
		case 24:                 //台阶左边缘定位
		{
			chassis_vz.Kp=18.0;
			if(distance<450)
			{
				chassis_data.vy=20000;
			}
			else
			{
				chassis_data.vy=0;
				step++;
			}
			break;	
		}
		
		case 25:                 //右移到一号字母
		{
			finf_cnt_last++;
			flag_uart_2=1;
			move_to_num_red();
			if(distance>400&&finf_cnt_last>5000)
			{
				step=29;
			}
			break;
		}
		
		case 26:                
		{
			move_time(0,-15000,1000);	
			break;
		}
		
		case 27:                 //右移到二号字母
		{		
			move_to_num_red();
			if(distance>400)
			{
				step=29;
			}
			break;
		}
		
		case 28:                //仓库右边缘定位
		{
			flag_uart_2=0;
			if(distance<400)
			{
				chassis_data.vy=-25000;
			}
			else 
			{
					chassis_data.vy=0;
				  step++;

			}	
			break;
		}
		
		case 29:              //后退并少量左移
		{
      move_time(-30000,16000,600);	
			move_Init();
			break;
		}
		
		case 30:             //夹爪抬至最高
		{
			if(move_cnt==0)
			{
				flag_first=1;
			}
			move_cnt++;
			if(move_cnt==2500)
			{
				move_cnt=0;
				pwm[5]=1490;		
	     __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				step++;
			}
			break;
		}
		
		case 31:               //前进至合适距离
		{
			if(distance>78)
			{
				pwm[5]=1350;		
	     __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				chassis_data.vx=15000;
			}
			else
			{
				pwm[5]=1490;		
	     __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				chassis_data.vx=0;
				if(flag_uart==0)
			  {
				memset(rx_data_uart1,0,80);
			  body[0].x=0;
			  body[0].y=0;
			  body[0].ID=-1;
				flag_uart=1;
				
			  }
				step++;
			}
			break;
		}
		
		case 32:                 //向左寻找目标
		{
			
      find_target();
			
			break;
		}
		
		
		case 33:                
		{
			if(flag_catch_ring==1&&hight_flag==0)//中间高度抓圆环///
			{
				step=36;
			}
			
			else if(flag_catch_ring==1&&hight_flag==1)//最高高度抓圆环///
			{
				step=49;
			}
			
			else if(flag_catch_ring==1&&hight_flag==2)//最低高度抓圆环///
			{
				step=52;
			}
			
			else if(flag_catch_square==1&&hight_flag==0)//中间高度抓物块///
			{
				step=39;
			}
			
			else if(flag_catch_square==1&&hight_flag==1)//最高高度抓物块///
			{
				step=43;
			}
			
			else if(flag_catch_square==1&&hight_flag==2)//最低高度抓物块///
			{
				step=55;
			}
			
			else
			{	
				step++;
			}
			
			break;
		}
		
		case 34:
		{
			move_time(0,12000,600);//移动一小段
			break;
		}
		
		
		case 35:                //回退
		{
			if(distance<350)
			{
				step=32;
			}
			break;
		}
		
		case 36:                   //这里开始抓圆环，先后退   
		{
			flag_catch_ring=0;
			flag_uart=0;
			if(distance<85)
			{
				chassis_data.vx=-20000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=5;
			}
			break;
		}
		
		
		case 37:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		
		
		case 39:
		{
			flag_catch_square=0;
			flag_uart=0;
			if(distance<85)
			{
				chassis_data.vx=-20000;
			}
			else
			{
				chassis_data.vx=0;
				step++;
			}
			break;
		}
		
		
		
		case 40:
		{
			flag_first=3;
			break;
		}
		
		
		case 41:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 42:
		{
			chassis_data.vx=0;
			chassis_data.vy=0;
			break;
		}
		
		case 43:
		{
			move_time(0,-15000,1200);//移动一小段
			break;
		}
		
		case 44:   //抓方块，先后退
		{
			flag_catch_square=0;
			flag_uart=0;
			pwm[5]=1200;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//收起夹爪
			if(distance<100)
			{
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				step++;

			}
			break;
		}
		
		case 45:
		{
			move_time(0,15000,1200);//移动一小段
			break;
		}
			
		case 46:
		{
			flag_first=7;
			break;
		}
		
		case 47:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 49:                   //这里开始抓圆环
		{
			flag_catch_ring=0;
			flag_uart=0;
			
			if(distance<110)
			{
				pwm[5]=1300;		
	    __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=8;
			}
			break;
		}
		
		case 50:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 52:
		{
			flag_catch_ring=0;
			flag_uart=0;
			if(distance<85)
			{
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=9;
			}
			break;
		}
		
		case 53:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 55:
		{
			flag_catch_square=0;
			flag_uart=0;
			if(distance<85)
			{
				chassis_data.vx=-15000;
			}
			else
			{
				chassis_data.vx=0;
				flag_first=10;
			}
			break;
		}
		
		case 56:
		{
			move_time(-28000,0,1200);//移动一小段
			break;
		}
		
		case 60:
		{
			chassis_data.vx=0;
			chassis_data.vy=0;
			step++;
	    break;
		}
		
		case 61:                              //完成阶梯任务后退
		{
			if(flag_pos_clear==2)
			{
				flag_pos_clear=1;
			}
			if(Car_Position_Set(-1350,0,4,1.5))
			{
				step++;
			}
			break;
		}
		
		case 62:                            //整车向后转
		{
      chassis_vz.Kp=40.0;
			if(imu_data.yaw>=-20)
			{
				chassis_data.target_yaw=-30.1;
			}
			if(imu_data.yaw<-20)
			{
				chassis_data.target_yaw=-90.0;
				if(fabs(chassis_data.target_yaw-imu_data.yaw)<0.5f)
			  {
					step++;  
				  flag_first=1;
			  }
			}
			break;
		}
		
		case 63:                          //左移
		{
			 chassis_vz.Kp=18.0;
			 move_time(0,30000,3500);
			 break;
		}
		
		case 64:                        //仓库左边缘定位
		{
			 chassis_vz.Kp=18.0;
			if(distance<400)
			{
				chassis_data.vy=15000;
			}
			else 
			{
					chassis_data.vy=0;
				  step++;
			}	
			break;
		}
		
		case 65:                      //右移一点，为了放圆环，需根据现场调整
		{
			 move_time(0,-12000,1300);
			 break;
		}
		
		case 66:                      //后退，完成机械臂变形
		{
			if(distance<230)
			{
				chassis_data.vx=-20000;
			}
			else 
			{
//				flag_first=1;
				chassis_data.vx=0;
				step++;
			}	
			break;
		}
		
		case 67:                     //抓取第一个圆环
		{
//			move_cnt++;
//			if(move_cnt>=2500&&move_cnt<=2520) flag_first=11;
			move_cnt++;
			if(move_cnt>=100&&move_cnt<=120) flag_first=11;
			break;
		}
		
		case 68:                    //前进至合适位置放圆环，需调整
		{
			move_cnt=0;
		
			if(distance>160)
			{
				chassis_data.vx=9200;
			}
			else 
			{
				chassis_data.vx=0;
				pwm[1]=1400;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				step++;
			}	
			break;
		}
		
			case 69:                          //放圆环
			{
				move_cnt++;
				if(move_cnt>400&&move_cnt<500)
				{
					pwm[5]=1200;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				}
				else if(move_cnt>1000&&move_cnt<1200)
				{
					pwm[1]=1600;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				else if(move_cnt>1500)
				{
					move_cnt=0;
					step++;
				}
				break;
			}
			
			case 70:                        //后退，完成机械臂变形 
			{
				if(distance<230)
				{
					chassis_data.vx=-20000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
				}	
				break;
			}
		
			case 71:                         //抓取第二个圆环
			{
				move_cnt++;
				if(move_cnt>=5&&move_cnt<=10) flag_first=11;
				break;
			}
		
			case 72:                      //前进至合适位置放圆环2，需调整
			{
				move_cnt=0;
				if(distance>160)
				{
					chassis_data.vx=9200;
				}
				else 
				{
					chassis_data.vx=0;
					pwm[1]=1400;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					step++;
				}	
				break;
			}
		
			case 73:                      //放圆环
			{
				move_cnt++;
				if(move_cnt>400&&move_cnt<500)
				{
					pwm[5]=1200;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				}
				else if(move_cnt>1000&&move_cnt<1200)
				{
					pwm[1]=1600;
				  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				else if(move_cnt>1800&&catch_ring_cnt==0)
				{
					move_cnt=0;
					catch_ring_cnt=1;
					step=70;
				}
				
				else if(move_cnt>1800&&catch_ring_cnt==1)
				{
					move_cnt=0;
					step++;
				}
				break;
			}
			
			case 74:                    //后退右移
			{
				move_time(-20000,-20000,1000);
				break;
			}
			
			case 75:                        //机械臂复位
			{
				pwm[0]=1600;
			  pwm[1]=1900;
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,1600);					
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,1900);
				step++;
				break;
			}
			
			case 76:
			{
				move_time(25000,-10000,1300);
				break;
			}
			
			case 77:                          //倒方块
			{
				 pwm[4]=1400;
			   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				 step++;
				 break;
			}
			
			case 78:                         //这里倒完方块，抖起来
			{
				move_cnt++;
				if(move_cnt<2100)
				{
					if(move_cnt%350<175)
					{
						chassis_data.vx=-28000;
					}
					else
					{
						chassis_data.vx=28000;
					}
				}
				else
				{
					move_cnt=0;
					step++;
					chassis_data.vx=0;
				}
				break;
			}
			
			case 79:                        //仓库右端定位
			{
				chassis_vz.Kp=18.0;
				if(distance<400)
				{
					chassis_data.vy=-15000;
				}
				else 
				{
					flag_first=1;
					pwm[5]=1100;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
					chassis_data.vy=0;
					step++;
				}	
				break;
			}
			
			case 80:                       //向左移一点
			{
				move_time(0,15000,3300);
				break;
			}
			
			case 81:                      //云台向后转
			{
				move_cnt++;
				DM_4340.angle_set=-157.2;
				flag_send_4340=1;
				
				if(move_cnt>1000)
				{
					move_cnt=0;
					step++;
					flag_send_4340=0;
				}
				break;
			}
			
			case 82:                      //后退，到达绕桩位置
			{
				if(distance<330)
				{
					chassis_data.vx=-10000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
				}	
				break;
			}
			
			case 83:                         //这里开始进行立桩绕行任务
			{
				last_cnt++;
				flag_uart=1;
				flag_vz=0;
				chassis_data.vz=45;
				chassis_data.vy=-chassis_data.vz*405;
				chassis_data.vx=0;
				pwm[4]=950;
			  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				pwm[5]=1500;
				__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				
				if(body[0].find_ID==target_num[0]||body[0].find_ID==target_num[1]&&body[0].score>0.6)
				{
					if(body[0].x<130&&body[0].x>70)
					{
			      find_last++;
						chassis_data.vx=0;
						chassis_data.vy=0;
						chassis_data.vz=0;
						step++;
					}
			  }
				
				if(last_cnt>2000&&imu_data.yaw>-90&&imu_data.yaw<-87)
				{
					step=92;
					last_cnt=0;
				}
				
				break;
			}
			
			case 84:
			{
				if(body[0].y<80)
				{
					stop_cnt++;
					chassis_data.vx=9800;
				}
				
				else if(body[0].y>120)
				{
					stop_cnt++;
					chassis_data.vx=-9800;
				}
				
				else
				{
					stop_cnt=0;
					chassis_data.vx=0;
					step++;
				}
				
				if(stop_cnt>1500)
				{
					body[0].find_ID=0;
					body[0].ID=-1;
					stop_cnt=0;
					memset(rx_data_uart1,0,80);
					step=83;
					
				}
				break;
			}
			
			case 85:
			{
				flag_uart=0;
				flag_first=20;
				step++;
				break;
			}
			
			case 87:
			{
				move_time(10000,0,750);
				break;
			}
			case 88:
			{
				move_cnt++;
				if(move_cnt<100)
				{
					pwm[5]=1200;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				}
				
				if(move_cnt>600)
				{
					pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
					flag_first=21;
					move_cnt=0;
					step++;
				}	
				break;
			}
			
			case 90:
			{
				move_time(-10000,0,800);
				break;
			}
			
			case 91:
			{
				step=83;
				break;
			}
			
			case 92:
			{
				chassis_data.vx=0;
				chassis_data.vy=0;
				chassis_data.vz=0;
				flag_vz=1;		
				chassis_data.target_yaw=-90.0;		
				if(find_last>1)
				{
					DM_4340.angle_set=22.8;
				  flag_send_4340=1;
					step=98;
				}
				else
				{
					pwm[5]=1180;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
					step=93;
				}
				break;

			}
			
			case 93:
			{
				if(distance<410)
				{
					chassis_data.vx=-10000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
				}	
				break;
			}
			
			case 94:
			{
				move_time(0,-12000,100);
				break;
			}
			
			case 95:
			{
				flag_first=88;
				step++;
				break;
				
			}
			
			case 97:
			{
				if(distance>180)
				{
					DM_4340.angle_set=22.8;
				  flag_send_4340=1;
					chassis_data.vx=20000;
				}
				else 
				{
					chassis_data.vx=0;
					step++;
					flag_first=100;
				}	
				break;
			}
			
			case 98:
			{
				if(distance>100)
				{
					chassis_data.vx=20000;
				}
				else 
				{
					chassis_data.vx=0;
					flag_send_4340=0;
					step++;
				}	
				break;
			}
			
			case 99:
			{
				move_time(0,20000,500);
				break;
			}
			
			case 100:
			{
				step++;
				break;
			}
			
			case 101:
			{
				move_cnt++;
				if(move_cnt<1800)
				{
				pwm[4]=1600;
			  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				}
				else
				{
					pwm[4]=800;
			   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
					move_cnt=0;
				 step++;
				}
				break;
			}
			
			case 102:
			{

				if(distance<400)
				{
					chassis_data.vy=-14000;
				}
				else 
				{
					pwm[0]=1600;
			    pwm[1]=1900;
			    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);					
			    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					chassis_data.vy=0;
					step++;
				}	
				break;
			}
			
		case 103:
			{
			  move_time(0,-50000,6600);
				break;
			}
			
			case 104:
			{
				move_time(-40000,0,3000);
				pwm[4]=500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,2300);
				break;
			}
			
	}
}












