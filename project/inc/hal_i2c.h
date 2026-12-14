#ifndef HAL_I2C_H
#define HAL_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include "dji_platform.h"

#define SDK_CC_ADDRESS_7BIT 0x2AU
uint8_t HalI2c_PrepareCc(void);

T_DjiReturnCode HalI2c_Init(T_DjiHalI2cConfig i2cConfig, T_DjiI2cHandle *i2cHandle);

T_DjiReturnCode HalI2c_DeInit(T_DjiI2cHandle i2cHandle);

T_DjiReturnCode HalI2c_WriteData(T_DjiI2cHandle i2cHandle, uint16_t devAddress, const uint8_t *buf,
                                  uint32_t len, uint32_t *realLen);

T_DjiReturnCode HalI2c_ReadData(T_DjiI2cHandle i2cHandle, uint16_t devAddress, uint8_t *buf,
                                 uint32_t len, uint32_t *realLen);

#ifdef __cplusplus
}
#endif

#endif
