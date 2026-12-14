#ifndef __SOFT_I2C_H
#define __SOFT_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* I2C pin definition - PA0(SCL), PA1(SDA) */
#define SOFT_I2C_SCL_PIN        GPIO_PINS_0
#define SOFT_I2C_SCL_PORT       GPIOA
#define SOFT_I2C_SDA_PIN        GPIO_PINS_1
#define SOFT_I2C_SDA_PORT       GPIOA

/* I2C timing - 降低速度提高稳定性，避免LED干扰 */
#define SOFT_I2C_DELAY_US       5   /* ~5us per half cycle = 100kHz (标准模式) */

/* I2C return codes */
#define SOFT_I2C_OK             0
#define SOFT_I2C_ERR_NACK       1
#define SOFT_I2C_ERR_TIMEOUT    2
#define SOFT_I2C_ERR_REGISTER_NACK 3
#define SOFT_I2C_ERR_READ_ADDR_NACK 4

/* Initialization */
void SoftI2C_Init(void);

/* Reset I2C bus */
void SoftI2C_Reset(void);

/* Basic I2C operations */
void SoftI2C_Start(void);
void SoftI2C_Stop(void);
uint8_t SoftI2C_SendByte(uint8_t data);
uint8_t SoftI2C_ReceiveByte(uint8_t ack);

/* High-level read/write with register address */
uint8_t SoftI2C_Write(uint8_t devAddr, uint8_t regAddr, const uint8_t *data, uint16_t len);
uint8_t SoftI2C_Read(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len);

/* Raw read/write without register address (for PSDK security chip) */
uint8_t SoftI2C_WriteRaw(uint8_t devAddr, const uint8_t *data, uint16_t len);
uint8_t SoftI2C_ReadRaw(uint8_t devAddr, uint8_t *data, uint16_t len);

/* Device detection */
uint8_t SoftI2C_IsDeviceReady(uint8_t devAddr);

#ifdef __cplusplus
}
#endif

#endif /* __SOFT_I2C_H */
