#include "INA226.h"

ina226_data_t ina226_data;
uint16_t dect[10];


void INA226_init(void)
{
	/*
	* ??????8.244ms,??????16,??????????????
	* ??????? = 8.244*16 = 131.9ms
	*/
	ina226_data.vol=0.0f;
	ina226_data.current=0.0f;
	ina226_data.power=0.0f;
    INA226_SetConfig(0x4727);

	/*
	* ???????? = 32768 * 0.0000025V = 0.08192V
	* ?????????????:??0.01R,???0.2mA
	* ??1
	* Current_LSB = ?????? / 2^15
	* Current_LSB = 5 / 32768 = 0.000152A ,?0.2ma
	* ??2
	* CAL = 0.00512/(Current_LSB*R)
	* CAL = 0.00512/(0.0002*0.01)=2560 = 0x0a00
	*/
    INA226_SetCalibrationReg(0x0a00);
}

float INA226_GetBusV(void)
{
	uint16_t regData;
	float fVoltage;
    regData = INA226_GetBusVReg();
	dect[0]=regData;
	fVoltage = regData * 0.00125f;/*???LSB = 1.25mV*/
	return fVoltage;
}


float INA226_GetCurrent()
{
	uint16_t regData;
	float fCurrent;
	regData = INA226_GetCurrentReg();
	if(regData >= 0x8000)	regData = 0;
	fCurrent = regData * 0.0002f;/*???LSB = 0.2mA,?????*/
	return fCurrent;
}

float INA226_GetPower()
{
	uint16_t regData;
	float fPower;
	regData = INA226_GetPowerReg();
	dect[2]=regData;
	fPower = regData * 0.005f;/*???LSB = ???LSB*25*/
	return fPower;
}

uint8_t INA226_SetConfig(uint16_t ConfigWord)
{
    uint8_t SentTable[3];
    SentTable[0] = INA226_CONFIG;
    SentTable[1] = (ConfigWord & 0xFF00) >> 8;
    SentTable[2] = (ConfigWord & 0x00FF);
    return HAL_I2C_Master_Transmit(&HI2CX, DEV_ADDR, SentTable, 3, 0x100);
}

uint16_t INA226_GetBusVReg()
{
    uint8_t SentTable[1] = {INA226_BUSV};
    uint8_t ReceivedTable[2];
    HAL_I2C_Master_Transmit(&HI2CX,DEV_ADDR, SentTable, 1, 0x100);
    if (HAL_I2C_Master_Receive(&HI2CX,DEV_ADDR, ReceivedTable, 2, 0x100) != HAL_OK){ 
			return 0xFF;
		}
    else {
			return ((uint16_t)ReceivedTable[0]<<8 | ReceivedTable[1]);
		}

}

uint8_t INA226_SetCalibrationReg(uint16_t ConfigWord)
{
    uint8_t SentTable[3];
    SentTable[0] = INA226_CALIB;
    SentTable[1] = (ConfigWord & 0xFF00) >> 8;
    SentTable[2] = (ConfigWord & 0x00FF);
    return HAL_I2C_Master_Transmit(&HI2CX, DEV_ADDR, SentTable, 3, 0x100);
}

uint16_t INA226_GetPowerReg()
{
    uint8_t SentTable[1] = {INA226_POWER};
    uint8_t ReceivedTable[2];
    HAL_I2C_Master_Transmit(&HI2CX,DEV_ADDR, SentTable, 1, 0x100);
    if (HAL_I2C_Master_Receive(&HI2CX,DEV_ADDR, ReceivedTable, 2, 0x100) != HAL_OK) {
			return 0xFF;
		}
    else {
			dect[3]=ReceivedTable[0];
			dect[3]=ReceivedTable[1];
			return ((uint16_t)ReceivedTable[0]<<8 | ReceivedTable[1]);
		}
}

uint16_t INA226_GetCurrentReg()
{
    uint8_t SentTable[1] = {INA226_CURRENT};
    uint8_t ReceivedTable[2];
    HAL_I2C_Master_Transmit(&HI2CX,DEV_ADDR, SentTable, 1, 0x10);
    if (HAL_I2C_Master_Receive(&HI2CX,DEV_ADDR, ReceivedTable, 2, 0x100) != HAL_OK) return 0xFF;
    else return ((uint16_t)ReceivedTable[0]<<8 | ReceivedTable[1]);
}



