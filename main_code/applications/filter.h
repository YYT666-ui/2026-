#ifndef FILTER_TASK_
#define FILTER_TASK_

#define MOVING_AVERAGE_SIZE 5

#include "math.h"
#include "pid.h"
#include "vofa.h"
#include "cmsis_os.h"
#include "usart.h"


typedef struct {
    float buffer[MOVING_AVERAGE_SIZE];  // 数据缓冲区（用于固定窗口）
    uint8_t index;                      // 当前索引
		float alpha;
    float ewma_value;                   // 指数加权平均值
		float oldest;
		uint8_t size;                       //<=MOVING_AVERAGE_SIZE
} WeightedFilter;

void weighted_filter_init(WeightedFilter *filter);
float ewma_filter_update(WeightedFilter *filter, float input);









#endif
