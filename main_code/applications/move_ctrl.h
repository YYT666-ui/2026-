#ifndef MOVE_CTRL_
#define MOVE_CTRL_

#include "Chassis_Code.h"
#include "bsp_can.h"
#include "cmsis_os.h"
#include "usart.h"
#include "stdio.h"
#include "string.h"
#include "configs.h"

void move_Resolving();
void move_step_Red();
void move_step_Blue();

#endif