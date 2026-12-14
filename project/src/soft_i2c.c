#include "soft_i2c.h"
#include "at32f435_437.h"

#define SCL_HIGH()      gpio_bits_set(SOFT_I2C_SCL_PORT, SOFT_I2C_SCL_PIN)
#define SCL_LOW()       gpio_bits_reset(SOFT_I2C_SCL_PORT, SOFT_I2C_SCL_PIN)
#define SDA_HIGH()      gpio_bits_set(SOFT_I2C_SDA_PORT, SOFT_I2C_SDA_PIN)
#define SDA_LOW()       gpio_bits_reset(SOFT_I2C_SDA_PORT, SOFT_I2C_SDA_PIN)
#define SDA_READ()      (gpio_input_data_bit_read(SOFT_I2C_SDA_PORT, SOFT_I2C_SDA_PIN) == SET)

static void SoftI2C_Delay(void)
{
    volatile uint32_t i;
    for (i = 0; i < SOFT_I2C_DELAY_US * 24; i++) {
        __NOP();
    }
}

void SoftI2C_Init(void)
{
    gpio_init_type pins;
    volatile uint32_t i;
    
    /* 确保GPIO时钟已使能 */
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    
    /* 设置为高电平（I2C总线空闲） */
    SCL_HIGH();
    SDA_HIGH();
    gpio_default_para_init(&pins);
    pins.gpio_mode = GPIO_MODE_OUTPUT;
    pins.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    pins.gpio_pull = GPIO_PULL_NONE; /* External pull-ups use the CC supply. */
    pins.gpio_pins = SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN;
    gpio_init(GPIOA, &pins);
    
    /* 延时等待电平稳定 */
    for (i = 0; i < 1000; i++) {
        __NOP();
    }
}

void SoftI2C_Reset(void)
{
    uint8_t i;
    
    SDA_HIGH();
    for (i = 0; i < 9; i++) {
        SCL_HIGH();
        SoftI2C_Delay();
        SCL_LOW();
        SoftI2C_Delay();
    }
    
    SoftI2C_Start();
    SoftI2C_Stop();
}

void SoftI2C_Start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    SoftI2C_Delay();
    SDA_LOW();
    SoftI2C_Delay();
    SCL_LOW();
    SoftI2C_Delay();
}

void SoftI2C_Stop(void)
{
    SDA_LOW();
    SCL_HIGH();
    SoftI2C_Delay();
    SDA_HIGH();
    SoftI2C_Delay();
}

uint8_t SoftI2C_SendByte(uint8_t data)
{
    uint8_t i;
    uint8_t ack;
    
    for (i = 0; i < 8; i++) {
        if (data & 0x80) {
            SDA_HIGH();
        } else {
            SDA_LOW();
        }
        data <<= 1;
        SoftI2C_Delay();
        SCL_HIGH();
        SoftI2C_Delay();
        SCL_LOW();
        SoftI2C_Delay();
    }
    
    SDA_HIGH();
    SoftI2C_Delay();
    SCL_HIGH();
    SoftI2C_Delay();
    ack = SDA_READ() ? SOFT_I2C_ERR_NACK : SOFT_I2C_OK;
    SCL_LOW();
    SoftI2C_Delay();
    
    return ack;
}

uint8_t SoftI2C_ReceiveByte(uint8_t ack)
{
    uint8_t i;
    uint8_t data = 0;
    
    SDA_HIGH();
    
    for (i = 0; i < 8; i++) {
        data <<= 1;
        SCL_HIGH();
        SoftI2C_Delay();
        if (SDA_READ()) {
            data |= 0x01;
        }
        SCL_LOW();
        SoftI2C_Delay();
    }
    
    if (ack) {
        SDA_LOW();
    } else {
        SDA_HIGH();
    }
    SoftI2C_Delay();
    SCL_HIGH();
    SoftI2C_Delay();
    SCL_LOW();
    SoftI2C_Delay();
    SDA_HIGH();
    
    return data;
}

uint8_t SoftI2C_IsDeviceReady(uint8_t devAddr)
{
    uint8_t result;
    
    SoftI2C_Start();
    result = SoftI2C_SendByte(devAddr << 1);
    SoftI2C_Stop();
    
    return (result == SOFT_I2C_OK) ? 1 : 0;
}

uint8_t SoftI2C_Write(uint8_t devAddr, uint8_t regAddr, const uint8_t *data, uint16_t len)
{
    uint16_t i;
    
    SoftI2C_Start();
    
    if (SoftI2C_SendByte(devAddr << 1) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_NACK;
    }
    
    if (SoftI2C_SendByte(regAddr) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_NACK;
    }
    
    for (i = 0; i < len; i++) {
        if (SoftI2C_SendByte(data[i]) != SOFT_I2C_OK) {
            SoftI2C_Stop();
            return SOFT_I2C_ERR_NACK;
        }
    }
    
    SoftI2C_Stop();
    return SOFT_I2C_OK;
}

uint8_t SoftI2C_Read(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len)
{
    uint16_t i;
    
    SoftI2C_Start();
    
    if (SoftI2C_SendByte(devAddr << 1) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_NACK;
    }
    
    if (SoftI2C_SendByte(regAddr) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_REGISTER_NACK;
    }
    
    SoftI2C_Start();
    
    if (SoftI2C_SendByte((devAddr << 1) | 0x01) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_READ_ADDR_NACK;
    }
    
    for (i = 0; i < len; i++) {
        data[i] = SoftI2C_ReceiveByte((i < (len - 1)) ? 1 : 0);
    }

    SoftI2C_Stop();
    return SOFT_I2C_OK;
}

uint8_t SoftI2C_WriteRaw(uint8_t devAddr, const uint8_t *data, uint16_t len)
{
    uint16_t i;

    SoftI2C_Start();

    if (SoftI2C_SendByte(devAddr << 1) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_NACK;
    }

    for (i = 0; i < len; i++) {
        if (SoftI2C_SendByte(data[i]) != SOFT_I2C_OK) {
            SoftI2C_Stop();
            return SOFT_I2C_ERR_NACK;
        }
    }

    SoftI2C_Stop();
    return SOFT_I2C_OK;
}

uint8_t SoftI2C_ReadRaw(uint8_t devAddr, uint8_t *data, uint16_t len)
{
    uint16_t i;

    SoftI2C_Start();

    if (SoftI2C_SendByte((devAddr << 1) | 0x01) != SOFT_I2C_OK) {
        SoftI2C_Stop();
        return SOFT_I2C_ERR_NACK;
    }

    for (i = 0; i < len; i++) {
        data[i] = SoftI2C_ReceiveByte((i < (len - 1)) ? 1 : 0);
    }

    SoftI2C_Stop();
    return SOFT_I2C_OK;
}
