#include "bsp_can.h"
#include "main.h"
#include "string.h"

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
  if(hcan == &hcan1)
	{	
		switch(rx_header.StdId)
		{
			  case 0x201:
				{
						Wheel_3508[0].motor_angle   = (rx_data[0] << 8 | rx_data[1]);
	          Wheel_3508[0].motor_speed   = (rx_data[2] << 8 | rx_data[3]);
					  Wheel_3508[0].speed_rpm=(float)Wheel_3508[0].motor_speed;
					  break;
				}
			  case 0x202:
				{
						Wheel_3508[1].motor_angle   = (rx_data[0] << 8 | rx_data[1]);
	          Wheel_3508[1].motor_speed   = (rx_data[2] << 8 | rx_data[3]);	      				
					  Wheel_3508[1].speed_rpm=(float)Wheel_3508[1].motor_speed;
					  break;
				}
			  case 0x203:
				{
						Wheel_3508[2].motor_angle   = (rx_data[0] << 8 | rx_data[1]);
	          Wheel_3508[2].motor_speed   = (rx_data[2] << 8 | rx_data[3]);          				
					  Wheel_3508[2].speed_rpm=(float)Wheel_3508[2].motor_speed;
					  break;
				}
			  case 0x204:
				{
						Wheel_3508[3].motor_angle   = (rx_data[0] << 8 | rx_data[1]);
	          Wheel_3508[3].motor_speed   = (rx_data[2] << 8 | rx_data[3]);      					
					  Wheel_3508[3].speed_rpm=(float)Wheel_3508[3].motor_speed;
					  break;
				}
				
				case 0x01:
			 {
				   DM_4340.motor_angle= (rx_data[1] << 8 | rx_data[2]);
				   DM_4340.angle=DM_4340.motor_angle/32767.0*180+180.0;
				   DM_4340.error_code=(0x00|rx_data[0]>>4);
				break;
			 }
						
		}
}
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	 CAN_RxHeaderTypeDef rx_header;
   uint8_t rx_data[8];
	 HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data);
	 if(hcan == &hcan2)
	 {
		 
	 }
}



void SendMotorCMD(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
	CAN_TxHeaderTypeDef send_data;
	uint32_t send_mail_box;
	uint8_t can_send_data[8];
	
	send_data.StdId = 0x200;
	send_data.IDE = CAN_ID_STD;
	send_data.RTR = CAN_RTR_DATA;
	send_data.DLC = 0x08;
	
	can_send_data[0] = motor1 >> 8;
	can_send_data[1] = motor1;
	can_send_data[2] = motor2 >> 8;
	can_send_data[3] = motor2;
	can_send_data[4] = motor3 >> 8;
	can_send_data[5] = motor3;
	can_send_data[6] = motor4 >> 8;
	can_send_data[7] = motor4;
	
	HAL_CAN_AddTxMessage(&hcan1, &send_data, &can_send_data[0], &send_mail_box);
}

void can_filter_init(void)
{
  CAN_FilterTypeDef can_filter_st;
	can_filter_st.FilterActivation = ENABLE;
	can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
	can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
	can_filter_st.FilterIdHigh = 0x0000;
	can_filter_st.FilterIdLow = 0x0000;
	can_filter_st.FilterMaskIdHigh = 0x0000;
	can_filter_st.FilterMaskIdLow = 0x0000;
	can_filter_st.FilterBank = 0;
	can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
	HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
	HAL_CAN_Start(&hcan1);
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

	CAN_FilterTypeDef can_filter_st2;
	can_filter_st2.FilterActivation = ENABLE;
	can_filter_st2.FilterMode = CAN_FILTERMODE_IDMASK;
	can_filter_st2.FilterScale = CAN_FILTERSCALE_32BIT;
	can_filter_st2.FilterIdHigh = 0x0000;
	can_filter_st2.FilterIdLow = 0x0000;
	can_filter_st2.FilterMaskIdHigh = 0x0000;
	can_filter_st2.FilterMaskIdLow = 0x0000;
	can_filter_st2.FilterBank = 0;
	can_filter_st2.FilterFIFOAssignment = CAN_RX_FIFO1;
	can_filter_st2.SlaveStartFilterBank = 14;
	can_filter_st2.FilterBank = 14;
	HAL_CAN_ConfigFilter(&hcan2, &can_filter_st2);
	HAL_CAN_Start(&hcan2);
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

}

