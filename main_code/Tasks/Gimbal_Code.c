#include "main.h"
#include "cmsis_os.h"
#include "can.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"
#include "Chassis_Code.h"
#include "vofa.h"
#include "Gimbal_Code.h"
#include "bsp_can.h"
#include "move_ctrl.h"
#include "tim.h"


float pwm[6];

uint16_t m;

uint16_t flag_move=8;            
uint8_t  flag_catch=1;
extern int16_t step;
extern Chassis_data chassis_data;


uint16_t p;

uint16_t a;

uint8_t flag_first=0;          //此标志位用于对圆盘机处进行操作

void gimbal_control(void const * argument)
{
	pwm[0]=1600;
	pwm[1]=1900;
  while(1)
  {
		
		  if(flag_first==1)//底盘任务将其赋值1，开始抬升至最高点(拨球）
		  {
				pwm[5]=1000;
				__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪打开
				
				
				pwm[4]=1000;
				__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);//接物盘降低，800是接球
				
				
				if(step<10)
				{
					if(pwm[0]>1250.0)
				{
					pwm[0]-=0.7;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				}
				if(pwm[1]>1200.0)
				{
					pwm[1]-=1.4;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				
				if(pwm[0]<=1250.0&&pwm[1]<=1200.0)
				{
					flag_first=0;
					osDelay(100);
					pwm[1]=1600;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);//将夹爪抬至最高
					
					osDelay(300);
					pwm[4]=700;
					__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  //收起接球
	
				}
				}
				else
				{
					if(pwm[0]>1250.0)
					{
						pwm[0]-=0.35;
						__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
					}
					if(pwm[1]>1200.0)
					{
						pwm[1]-=0.7;
						__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					}
					
					if(pwm[0]<=1250.0&&pwm[1]<=1200.0)
					{
						flag_first=0;
						osDelay(100);
						pwm[1]=1600;
						__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);//将夹爪抬至最高
						
						osDelay(300);
						

							pwm[4]=550;
							__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  //收起接球

						
		
					}
			}
		 }
			
		 else if(flag_first==2)//下降拨球的位置
		 {
			 pwm[5]=1550;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
					
			 if(pwm[0]>1200.0)
			  {
					pwm[0]-=0.1;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				}
				if(pwm[1]>1380.0)
				{
					pwm[1]-=0.18;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				
				if(pwm[0]<=1200.0&&pwm[1]<=1380.0)
				{
					flag_first=0;			
				}
				
		 }
		 
		 else if(flag_first==3)//3跟4为在最中间处把方块夹起，放下并恢复夹爪
		 {	 
			   pwm[5]=1220;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
			 
			   osDelay(500);
			 
			   while(pwm[0]<=1250||pwm[1]>=1400)
				 {
					 if(pwm[0]<=1250)
					 {
							pwm[0]+=0.2;
					 }
					 
					 if(pwm[1]>1400)
					 {
							pwm[1]-=0.2;
					 }
					 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					 osDelay(1);
				 }
			 
//			   pwm[0]=1250;
//					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
//			 
//				 pwm[1]=1400;
//				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			   
			   osDelay(800);
			 
			   pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪抓
			   
			   osDelay(500);
			 
			    pwm[1]=1600;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			   osDelay(800);
				 step++;                                             //后退
				 
				 osDelay(1000);
				 
				 while(pwm[0]<=1400||pwm[1]<=1620)
				 {
					 if(pwm[0]<=1400)
					 {
							pwm[0]+=0.2;
					 }
					 
					 if(pwm[1]<=1620)
					 {
							pwm[1]+=0.2;
					 }
					 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					 osDelay(1);
					 
					 pwm[4]=880;
				   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  
				 }
				 
//				 pwm[0]=1400;
//			   pwm[1]=1620;
//			   pwm[4]=880;
//				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  
//			 
//			   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
//				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				 
				 osDelay(500);
				 
				 pwm[5]=1300;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪放
				 
				 flag_first=4;
			 
		 }
		 
		 else if(flag_first==4)
		 {
			  if(pwm[0]>1180.0)
				{
					pwm[0]-=0.15;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				}
				if(pwm[1]>1200.0)
				{
					pwm[1]-=0.5;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				
				if(pwm[0]<=1180.0&&pwm[1]<=1200.0)
				{
					flag_first=0;
					osDelay(100);
					pwm[1]=1550;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);//将夹爪抬至最高
					
					 pwm[5]=1470;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);
					
					osDelay(550);
					
					pwm[4]=629;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
					step=31;				
				}
				
				
		 }
		 
		 else if(flag_first==5)                                         //5跟6是中间高度抓圆环
		 {
				 pwm[5]=1220;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
			 
			   osDelay(500);
			 
			   while(pwm[0]<=1250||pwm[1]>=1340)
				 {
					 if(pwm[0]<=1250)
					 {
							pwm[0]+=0.2;
					 }
					 
					 if(pwm[1]>1340)
					 {
							pwm[1]-=0.2;
					 }
					 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					 osDelay(1);
				 }
			   
			   osDelay(1000);
			 
			   pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪抓
			   
			   osDelay(500);
			 
			    pwm[1]=1600;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			   osDelay(800);
				 step++;                                             //后退
				 
				 osDelay(1000);
				 
				 pwm[4]=900;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
         
				 osDelay(100);
				 
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,2000);
			 
			   flag_first=6;
			 

			 
		 }
		 
		 else if(flag_first==6)
		 {
			  if(pwm[0]<1550.0)
				{
					pwm[0]+=0.28;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				}
				if(pwm[1]<1930.0)
				{
					pwm[1]+=0.3;
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				}
				
				if(pwm[0]>=1550.0&&pwm[1]>=1930.0)
				{
					flag_first=0;
					osDelay(800);
					pwm[5]=1100;
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
					
					osDelay(400);
					
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,1400);
					
					osDelay(500);
					
					step=30;
				
				}
				
		 }
		 
		 else if(flag_first==7)//从这里开始7为在最高点抓物块
		 {
			 
			 pwm[5]=1250;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//打开夹爪
			 
			 osDelay(500);
			 
			  pwm[1]=1300;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			 osDelay(500);
			 
			  pwm[5]=1550;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//收起夹爪
			 
			 osDelay(500);
			 
			 pwm[0]=1250;
			 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]); //把爪子抬到最高
			 
			 pwm[1]=1600;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				
				osDelay(800);
				
				step++;
				
				osDelay(1100);
				
				while(pwm[0]<1400||pwm[1]<1620)
				{
					pwm[0]+=0.3;
					pwm[1]+=0.1;
					
					 pwm[4]=880;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  
			 
			   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
					
					
					osDelay(1);
				}
			 
//			   pwm[0]=1400;
//			   pwm[1]=1620;
//			   pwm[4]=880;
//				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  
//			 
//			   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
//				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			   osDelay(1000);
				 
				 pwm[5]=1300;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 
				 osDelay(800);
				 
				 pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);	
				 step=30;
		 }
		 
		 else if(flag_first==8)//从这里开始8为在最高点抓圆环
		 {

			 
			 pwm[5]=1200;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//打开夹爪
			 
			 osDelay(500);
			 
			  pwm[1]=1380;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			 osDelay(500);
			 
			  pwm[5]=1500;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//收起夹爪
			 
			 osDelay(500);
			 
			 pwm[0]=1200;
			 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]); //把爪子抬到最高
			 
			 pwm[1]=1550;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				
				osDelay(800);
				
				step++;
				
				osDelay(1100);
				
				pwm[4]=900;
				__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
         
				osDelay(100);
				 
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,2000);
				
				flag_first=6;
		 }
		 
		  else if(flag_first==9)//从这里开始9为在最低点抓圆环
		 {
			 
			 
			 pwm[5]=1300;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//打开夹爪
			 
			 
			 if(pwm[1]>1190)
			 {
				 pwm[1]-=0.4;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 else
			 {
						pwm[0]=1200;
						__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]); //把爪子抬到最高
					 
					 osDelay(800);
					 
						pwm[5]=1550;
					 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//收起夹爪
					 
					 osDelay(500);
					 
					 pwm[0]=1250;
					 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]); //把爪子抬到最高
					 
					 pwm[1]=1600;
						__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
						
						osDelay(800);
						
						step++;
						
						osDelay(1100);
						
						pwm[4]=900;
						__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
						 
						osDelay(100);
						 
						__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,2000);
						
						flag_first=6;
			}
		 }
		 
		  else if(flag_first==10)//从这里开始10为在最低点抓物块
		 {
			 
			 pwm[5]=1210;
			__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//打开夹爪
			 
			 if(pwm[1]>1190)
			 {
				 pwm[1]-=0.4;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
			 else
			 {
			 
			  pwm[1]=1200;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			  pwm[0]=1200;
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]); //把爪子抬到最高
			 
			 osDelay(800);
			 
			  pwm[5]=1500;
			 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//收起夹爪
			 
			 osDelay(500);
			 
			 pwm[0]=1250;
			 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]); //把爪子抬到最高
			 
			 pwm[1]=1600;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				
				osDelay(500);
				
				step++;
				
				osDelay(1100);
				
				 pwm[0]=1400;
			   pwm[1]=1620;
			   pwm[4]=880;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  
			 
			   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			   osDelay(1000);
				 
				 pwm[5]=1300;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 
				 osDelay(800);
				 
				 pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);	
				 step=30;
			 }
		 }
		 
		 else if(flag_first==11)//夹爪在圆环处待命
		 {
			  pwm[4]=1000;
			  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
			 
			 pwm[5]=1100;
				__HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
			 
			 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,1950);
			 
			 
			 if(pwm[0]<1550)
			 {
				 pwm[0]+=0.3;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);			
			 }
			 
			 if(pwm[1]<1895)
			 {
				 pwm[1]+=0.4;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
			 if(pwm[0]>=1550&&pwm[1]>=1895)
			 {

				 osDelay(500);
				 pwm[5]=1600;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 osDelay(200);
				 flag_first=12;
				 
				  pwm[4]=700;
			   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				 
			 }
		 }
			 
			else if(flag_first==12)
		 {
			  
			 
			 if(pwm[1]<2100)
			 {
				  pwm[4]=1000;
			    __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
				  pwm[1]+=0.3;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
			  if(pwm[1]>=2100)
			 {
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				 pwm[0]=1500;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);		
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,1980);
				 osDelay(600);
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,1200);
				 osDelay(500);
				 
				 flag_first=13;
			 }
		 }
		 
		 else if(flag_first==13)
		 {
			 if(pwm[0]>1200)
			 {
				 pwm[0]-=0.35;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);		
			 }
			 if(pwm[1]>1200)
			 {
				 pwm[1]-=0.8;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
				if(pwm[0]<=1200&&pwm[1]<=1200)
			 {
				 osDelay(800);
				 pwm[4]=700;
			   __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
//				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);	
//				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				 osDelay(500);
				 pwm[1]=1550;
				__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
				 flag_first=0;
				 step++;
			 }

		 }
		 
		 else if(flag_first==20)
		 {
			 if(pwm[1]>1350)
			 {
				 pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 pwm[1]-=0.3;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
			 if(pwm[1]<=1350)
			 {
				 osDelay(800);
				 step++;
				 flag_first=0;
			 }
		 }
		 
		  else if(flag_first==21)
		 {
			 if(pwm[1]<1550)
			 {
				 pwm[1]+=0.5;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 

			 if(pwm[1]>=1550)
			 {
				 osDelay(500);
				 flag_first=0;
				 step=90;
			 }
		 }
		 
		 else if(flag_first==22)
		 {
			 if(pwm[1]>1550)
			 {
				 pwm[1]-=0.5;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
			 if(pwm[0]>1250)
			 {
				  pwm[0]-=0.4;
				  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);	
			 }
			 
			 if(pwm[0]<=1250&&pwm[1]<=1550)
			 {
				 osDelay(500);
				  pwm[5]=1500;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 flag_first=0;
				 step++;
			 }
		 }
		 
		 else if(flag_first==88)
		 {
			 if(pwm[1]>1350)
			 {
				 pwm[5]=1200;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 pwm[1]-=0.3;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 
			 if(pwm[1]<=1350)
			 {
				 osDelay(800);
				  pwm[5]=1550;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
				 flag_first=89;
			 }
		 }
		 
		 else if(flag_first==89)
		 {
			  if(pwm[1]<1550)
			 {
				 pwm[1]+=0.5;
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 }
			 

			 if(pwm[1]>=1550)
			 {
				 osDelay(500);
				 flag_first=0;
				 step++;
			 }
		 }
		 
		 else if(flag_first==100)
		 {
			   pwm[0]=1400;
			   pwm[1]=1620;
			   pwm[4]=880;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);  
			 
			   __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);
				 __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			 
			   osDelay(800);
				 
				 pwm[5]=1300;
				 __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
			 
			 flag_first=0;
		 }
		 
		 
		 
		 else
		 {
			
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3,pwm[0]);			
					__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4,pwm[1]);
			  
				  __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_1,pwm[4]);
			 
			    __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2,pwm[5]);//夹爪
			 
//			    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2,m);
		 }

    osDelay(1);
  }
  
}


void can_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
	static uint32_t TxMailbox; __IO uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;
	

	CAN_TxHeaderTypeDef motor_send_data;
  uint8_t can_send_data[8];
	

	// 除去ID地址和功能码后的数据长度
	j = len - 2;

	// 发送数据
	while(i < j)
	{
		// 数据个数
		k = j - i;

		// 填充缓存
		motor_send_data.StdId = 0x00;
		motor_send_data.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
		can_send_data[0] = cmd[1];
		motor_send_data.IDE = CAN_ID_EXT;
		motor_send_data.RTR = CAN_RTR_DATA;

		// 小于8字节命令
		if(k < 8)
		{
			for(l=0; l < k; l++,i++) { can_send_data[l + 1] = cmd[i + 2]; } motor_send_data.DLC = k + 1;
		}
		// 大于8字节命令，分包发送，每包数据最多发送8个字节
		else
		{
			for(l=0; l < 7; l++,i++) { can_send_data[l + 1] = cmd[i + 2]; } motor_send_data.DLC = 8;
		}

		// 发送数据
		HAL_CAN_AddTxMessage((&hcan1), (CAN_TxHeaderTypeDef *)(&motor_send_data), (uint8_t *)(&can_send_data), (&TxMailbox));

		// 记录发送的第几包的数据
		++packNum;
	}
}

void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint8_t snF)
{
  __IO static uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0xF6;                       // 功能码
  cmd[2] =  dir;                        // 方向
  cmd[3] =  (uint8_t)(vel >> 8);        // 速度(RPM)高8位字节
  cmd[4] =  (uint8_t)(vel >> 0);        // 速度(RPM)低8位字节
  cmd[5] =  acc;                        // 加速度，注意：0是直接启动
  cmd[6] =  snF;                        // 多机同步运动标志
  cmd[7] =  0x6B;                       // 校验字节
  
  // 发送命令
  can_SendCmd(cmd, 8);
}

void Emm_V5_Pos_Control(uint8_t dir, uint16_t vel, uint32_t clk)
{
  __IO static uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0]  =  0x01;                      // 地址
  cmd[1]  =  0xFD;                      // 功能码
  cmd[2]  =  dir;                       // 方向
  cmd[3]  =  (uint8_t)(vel >> 8);       // 速度(RPM)高8位字节
  cmd[4]  =  (uint8_t)(vel >> 0);       // 速度(RPM)低8位字节 
  cmd[5]  =  0;                         // 加速度，注意：0是直接启动
  cmd[6]  =  (uint8_t)(clk >> 24);      // 脉冲数(bit24 - bit31)
  cmd[7]  =  (uint8_t)(clk >> 16);      // 脉冲数(bit16 - bit23)
  cmd[8]  =  (uint8_t)(clk >> 8);       // 脉冲数(bit8  - bit15)
  cmd[9]  =  (uint8_t)(clk >> 0);       // 脉冲数(bit0  - bit7 )
  cmd[10] =  1;                       // 相位/绝对标志，false为相对运动，true为绝对值运动
  cmd[11] =  0;                       // 多机同步运动标志，false为不启用，true为启用
  cmd[12] =  0x6B;                      // 校验字节
  
  // 发送命令
  can_SendCmd(cmd, 13);
}

void can_send_4340_Enable()
{
	uint32_t send_mail_box;
	CAN_TxHeaderTypeDef motor_send_data;
  uint8_t can_send_data[8];
	
	motor_send_data.StdId = 0x101;
	motor_send_data.IDE = CAN_ID_STD;
	motor_send_data.RTR = CAN_RTR_DATA;
	motor_send_data.DLC = 0x08;
	
  can_send_data[0]=0xFF;
	can_send_data[1]=0xFF;
	can_send_data[2]=0xFF;
	can_send_data[3]=0xFF;
	can_send_data[4]=0xFF;
	can_send_data[5]=0xFF;
	can_send_data[6]=0xFF;
	can_send_data[7]=0xFC;
	
	HAL_CAN_AddTxMessage(&hcan1, &motor_send_data, can_send_data, &send_mail_box);
	
}

void can_send_4340_Position(float angle,float speed)
{
	uint32_t send_mail_box;
	CAN_TxHeaderTypeDef motor_send_data;
  uint8_t can_send_data[8];
	
	motor_send_data.StdId = 0x101;
	motor_send_data.IDE = CAN_ID_STD;
	motor_send_data.RTR = CAN_RTR_DATA;
	motor_send_data.DLC = 0x08;
	
	angle=angle/(180.0/(PI));//角度转弧度
	speed=speed/(180.0/(PI));//角度转弧度
	
	memcpy(&can_send_data[0],&angle,4);
	memcpy(&can_send_data[4],&speed,4);
	
	HAL_CAN_AddTxMessage(&hcan1, &motor_send_data, can_send_data, &send_mail_box);
	
}







