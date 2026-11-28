#include "color.h"
#include <math.h>

// 内部辅助函数：向TCS34725写入数据
static HAL_StatusTypeDef TCS34725_Write(I2C_HandleTypeDef *hi2c, uint8_t subAddr, uint8_t *dataBuffer, uint8_t bytesNumber) {
    uint8_t sendBuffer[10] = {0};
    sendBuffer[0] = subAddr | TCS34725_COMMAND_BIT;
    for (int i = 0; i < bytesNumber; i++) {
        sendBuffer[i + 1] = dataBuffer[i];
    }
    // 使用HAL库的I2C发送函数
    return HAL_I2C_Master_Transmit(hi2c, TCS34725_ADDRESS << 1, sendBuffer, bytesNumber + 1, 100);
}

// 内部辅助函数：从TCS3-725读取数据
static HAL_StatusTypeDef TCS34725_Read(I2C_HandleTypeDef *hi2c, uint8_t subAddr, uint8_t *dataBuffer, uint8_t bytesNumber) {
    uint8_t cmd = subAddr | TCS34725_COMMAND_BIT;
    // 先发送要读取的寄存器地址
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, TCS34725_ADDRESS << 1, &cmd, 1, 100);
    if (status != HAL_OK) return status;
    // 再读取指定长度的数据
    return HAL_I2C_Master_Receive(hi2c, TCS34725_ADDRESS << 1, dataBuffer, bytesNumber, 100);
}

// 设置积分时间
void TCS34725_SetIntegrationTime(I2C_HandleTypeDef *hi2c, uint8_t time) {
    TCS34725_Write(hi2c, TCS34725_ATIME, &time, 1);
}

// 设置增益
void TCS34725_SetGain(I2C_HandleTypeDef *hi2c, uint8_t gain) {
    TCS34725_Write(hi2c, TCS34725_CONTROL, &gain, 1);
}

// 使能传感器
void TCS34725_Enable(I2C_HandleTypeDef *hi2c) {
    uint8_t cmd = TCS34725_ENABLE_PON;
    TCS34725_Write(hi2c, TCS34725_ENABLE, &cmd, 1);
    cmd = TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN;
    TCS34725_Write(hi2c, TCS34725_ENABLE, &cmd, 1);
    HAL_Delay(3); // 等待ADC稳定，原代码中被注释，这里建议加上
}

// 初始化函数
uint8_t TCS34725_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t id = 0;
    // 读取设备ID
    if (TCS34725_Read(hi2c, TCS34725_ID, &id, 1) != HAL_OK) {
        return 0; // 读取失败
    }
    // 检查ID是否为TCS34725或TCS34727
    if (id == 0x44 || id == 0x4D) {
        TCS34725_SetIntegrationTime(hi2c, TCS34725_INTEGRATIONTIME_50MS);
        TCS34725_SetGain(hi2c, TCS34725_GAIN_1X);
        TCS34725_Enable(hi2c);
        return 1; // 初始化成功
    }
    return 0; // ID不匹配
}

// 获取原始数据
uint8_t TCS34725_GetRawData(I2C_HandleTypeDef *hi2c, COLOR_RGBC *rgbc) {
    uint8_t status = 0;
    // 检查数据是否有效
    if (TCS34725_Read(hi2c, TCS34725_STATUS, &status, 1) != HAL_OK) {
        return 0;
    }
    if (status & TCS34725_STATUS_AVALID) {
        uint8_t data[8];
        // 一次性读取所有通道的数据，提高效率
        if (TCS34725_Read(hi2c, TCS34725_CDATAL, data, 8) == HAL_OK) {
            rgbc->c = (data[1] << 8) | data[0];
            rgbc->r = (data[3] << 8) | data[2];
            rgbc->g = (data[5] << 8) | data[4];
            rgbc->b = (data[7] << 8) | data[5];
            return 1; // 数据获取成功
        }
    }
    return 0; // 数据无效或读取失败
}

// RGB转HSL算法 (直接移植自原代码，仅修复了部分逻辑)
void RGBtoHSL(COLOR_RGBC *Rgb, COLOR_HSL *Hsl) {
    // 为了简化，这里直接使用0-255范围进行计算
    float r = Rgb->r * 255.0 / 65535.0;
    float g = Rgb->g * 255.0 / 65535.0;
    float b = Rgb->b * 255.0 / 65535.0;

    float maxVal = fmaxf(fmaxf(r, g), b);
    float minVal = fminf(fminf(r, g), b);
    float difVal = maxVal - minVal;

    // 计算亮度 L
    Hsl->l = (uint8_t)((maxVal + minVal) / 2.0 / 255.0 * 100);

    if (maxVal == minVal) {
        Hsl->h = 0;
        Hsl->s = 0;
    } else {
        // 计算饱和度 S
        if (Hsl->l <= 50) {
            Hsl->s = (uint8_t)((difVal / (maxVal + minVal)) * 100);
        } else {
            Hsl->s = (uint8_t)((difVal / (2.0 - (maxVal + minVal))) * 100);
        }

        // 计算色调 H
        float h = 0;
        if (maxVal == r) {
            h = (g - b) / difVal;
            if (g < b) h += 6;
        } else if (maxVal == g) {
            h = 2 + (b - r) / difVal;
        } else {
            h = 4 + (r - g) / difVal;
        }
        h *= 60;
        Hsl->h = (uint16_t)h;
    }
}

