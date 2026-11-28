#include "Chassis_Code.h"
#include "bsp_can.h"
#include "pid.h"
#include "cmsis_os.h"
#include "math.h"
#include "usart.h"
#include "stdio.h"
#include "string.h"
#include "filter.h"
#include "configs.h"


float alpha=0.4;


void weighted_filter_init(WeightedFilter *filter) {
    memset(filter->buffer, 0, sizeof(filter->buffer));
    filter->index = 0;
    filter->ewma_value = 0;
		filter->oldest = 0;
		filter->alpha = alpha;
}

float ewma_filter_update(WeightedFilter *filter, float input) {
	  
	  filter->ewma_value -= filter->oldest * powf((1 - filter->alpha),MOVING_AVERAGE_SIZE-1)  * filter->alpha; 
	  filter->ewma_value += input * powf((1 - filter->alpha),MOVING_AVERAGE_SIZE-1)  * filter->alpha; 

    filter->buffer[filter->index] = input;
    filter->index = (filter->index + 1) % MOVING_AVERAGE_SIZE;
    filter->oldest = filter->buffer[filter->index];

		
    filter->ewma_value = filter->alpha * input + (1 - filter->alpha) * filter->ewma_value;
	
    if( fabs(filter->oldest - filter->ewma_value) < 0.08* fabs(filter->ewma_value))
			return filter->ewma_value;
		else
			return input;
}
















