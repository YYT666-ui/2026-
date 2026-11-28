#ifndef _STRUCT_
#define _STRUCT_

typedef signed char int8_t;
typedef signed short int int16_t;
typedef signed int int32_t;
typedef signed long long int64_t;

/* exact-width unsigned integer types */
typedef unsigned char uint8_t;
typedef unsigned short int uint16_t;
typedef unsigned int uint32_t;
typedef unsigned long long uint64_t;
typedef unsigned char bool_t;
typedef float fp32;
typedef double fp64;

#define PI 3.14159265358979

// 电机减速比
#define GEAR_RATIO 19.2f  
// 电机机械角度分辨率（0~8191 对应 360°）
#define ENCODER_RESOLUTION 8192 















#endif