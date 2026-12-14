#include "cc_i2c.h"
#include "wk_i2c.h"
#include "wk_usart.h"
#include "cdc_vcp.h"
#include "FreeRTOS.h"
#include "task.h"

#define CC_ADDR_7BIT                     0x50U
#define CC_READ_LEN                      16U
#define CC_WAIT_LOOPS                    200000U

static void Cc_Put(uint8_t byte)
{
    while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET) {
    }
    usart_data_transmit(USART1, byte);
    while (usart_flag_get(USART2, USART_TDBE_FLAG) == RESET) {
    }
    usart_data_transmit(USART2, byte);
    (void)CdcVcp_Write(&byte, 1U);
}

static void Cc_Print(const char *text)
{
    while (*text != '\0') {
        Cc_Put((uint8_t)*text);
        text++;
    }
}

static void Cc_PrintHex(uint8_t value)
{
    static const char digits[] = "0123456789ABCDEF";

    Cc_Put((uint8_t)digits[value >> 4]);
    Cc_Put((uint8_t)digits[value & 0x0FU]);
}

static uint8_t Cc_Wait(uint32_t flag)
{
    uint32_t loops = CC_WAIT_LOOPS;

    while (loops > 0U) {
        if (i2c_flag_get(I2C2, flag) == SET) {
            return 1U;
        }
        if ((i2c_flag_get(I2C2, I2C_ACKFAIL_FLAG) == SET) ||
            (i2c_flag_get(I2C2, I2C_BUSERR_FLAG) == SET) ||
            (i2c_flag_get(I2C2, I2C_ARLOST_FLAG) == SET)) {
            return 0U;
        }
        loops--;
    }
    return 0U;
}

static void Cc_Clear(void)
{
    i2c_flag_clear(I2C2, I2C_ACKFAIL_FLAG | I2C_BUSERR_FLAG | I2C_ARLOST_FLAG | I2C_STOPF_FLAG);
}

static uint8_t Cc_Probe(uint8_t addr7)
{
    uint32_t loops = CC_WAIT_LOOPS;

    Cc_Clear();
    i2c_transmit_set(I2C2, (uint16_t)(addr7 << 1), 0, I2C_AUTO_STOP_MODE, I2C_GEN_START_WRITE);
    while (loops > 0U) {
        if (i2c_flag_get(I2C2, I2C_ACKFAIL_FLAG) == SET) {
            Cc_Clear();
            return 0U;
        }
        if ((i2c_flag_get(I2C2, I2C_STOPF_FLAG) == SET) ||
            (i2c_flag_get(I2C2, I2C_TDC_FLAG) == SET)) {
            Cc_Clear();
            return 1U;
        }
        if ((i2c_flag_get(I2C2, I2C_BUSERR_FLAG) == SET) ||
            (i2c_flag_get(I2C2, I2C_ARLOST_FLAG) == SET)) {
            Cc_Clear();
            return 0U;
        }
        loops--;
    }
    Cc_Clear();
    return 0U;
}

static uint8_t Cc_Scan(uint8_t *found)
{
    uint8_t addr;
    uint8_t count = 0U;

    Cc_Print("CC scan");
    for (addr = 0x08U; addr < 0x78U; addr++) {
        if (Cc_Probe(addr) != 0U) {
            Cc_Print(" ");
            Cc_PrintHex(addr);
            if (count == 0U) {
                *found = addr;
            }
            count++;
        }
    }
    if (count == 0U) {
        Cc_Print(" none");
    }
    Cc_Print("\r\n");
    return count;
}

static uint8_t Cc_Read(uint8_t addr7, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    Cc_Clear();
    i2c_transmit_set(I2C2, (uint16_t)(addr7 << 1), len, I2C_AUTO_STOP_MODE, I2C_GEN_START_READ);

    for (i = 0U; i < len; i++) {
        if (Cc_Wait(I2C_RDBF_FLAG) == 0U) {
            i2c_stop_generate(I2C2);
            return 0U;
        }
        buf[i] = i2c_data_receive(I2C2);
    }

    if (Cc_Wait(I2C_STOPF_FLAG) == 0U) {
        return 0U;
    }
    i2c_flag_clear(I2C2, I2C_STOPF_FLAG);
    return 1U;
}

void Cc_Task(void *argument)
{
    uint8_t data[CC_READ_LEN];
    uint8_t i;
    uint8_t addr = CC_ADDR_7BIT;
    uint8_t found = 0U;

    (void)argument;
    Cc_Print("CC task start\r\n");
    vTaskDelay(pdMS_TO_TICKS(500));

    while (1) {
        if (found == 0U) {
            found = Cc_Scan(&addr);
            if (found == 0U) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }
        if (Cc_Read(addr, data, CC_READ_LEN) == 0U) {
            Cc_Print("CC I2C read fail addr=");
            Cc_PrintHex(addr);
            Cc_Print(" sts=");
            Cc_PrintHex((uint8_t)(I2C2->sts >> 24));
            Cc_PrintHex((uint8_t)(I2C2->sts >> 16));
            Cc_PrintHex((uint8_t)(I2C2->sts >> 8));
            Cc_PrintHex((uint8_t)I2C2->sts);
            Cc_Print("\r\n");
            Cc_Clear();
            found = 0U;
        } else {
            Cc_Print("CC:");
            for (i = 0U; i < CC_READ_LEN; i++) {
                Cc_Print(" ");
                Cc_PrintHex(data[i]);
            }
            Cc_Print("\r\n");
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
