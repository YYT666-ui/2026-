#ifndef __COLOR_H
#define __COLOR_H

#include "main.h" // 包含主头文件以获取HAL库定义

// TCS34725 寄存器地址定义 (与原代码一致)
#define TCS34725_ADDRESS            (0x29)
#define TCS34725_COMMAND_BIT        (0x80)
#define TCS34725_ENABLE             (0x00)
#define TCS34725_ENABLE_PON         (0x01)
#define TCS34725_ENABLE_AEN         (0x02)
#define TCS34725_ATIME              (0x01)
#define TCS34725_CONTROL            (0x0F)
#define TCS34725_STATUS             (0x13)
#define TCS34725_STATUS_AVALID      (0x01)
#define TCS34725_CDATAL             (0x14)
#define TCS34725_RDATAL             (0x16)
#define TCS34725_GDATAL             (0x18)
#define TCS34725_BDATAL             (0x1A)
#define TCS34725_ID                 (0x12)

// 积分时间定义 (与原代码一致)
#define TCS34725_INTEGRATIONTIME_50MS (0xD5)

// 增益定义 (与原代码一致)
#define TCS34725_GAIN_1X              (0x02)

// 数据结构体定义 (与原代码一致)
typedef struct {
    uint16_t c;
    uint16_t r;
    uint16_t g;
    uint16_t b;
} COLOR_RGBC;

typedef struct {
    uint16_t h;
    uint8_t s;
    uint8_t l;
} COLOR_HSL;

// 函数声明
uint8_t TCS34725_Init(I2C_HandleTypeDef *hi2c);
void TCS34725_SetIntegrationTime(I2C_HandleTypeDef *hi2c, uint8_t time);
void TCS34725_SetGain(I2C_HandleTypeDef *hi2c, uint8_t gain);
void TCS34725_Enable(I2C_HandleTypeDef *hi2c);
uint8_t TCS34725_GetRawData(I2C_HandleTypeDef *hi2c, COLOR_RGBC *rgbc);
void RGBtoHSL(COLOR_RGBC *Rgb, COLOR_HSL *Hsl);

#endif







































