/* add user code begin Header */
/**
  **************************************************************************
  * @file     main.c
  * @brief    main program
  **************************************************************************
  *
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  * SPDX-License-Identifier: BSD-3-Clause
  *
  **************************************************************************
  */
/* add user code end Header */

/* Includes ------------------------------------------------------------------*/
#include "at32f435_437_wk_config.h"
#include "wk_acc.h"
#include "wk_spi.h"
#include "wk_i2c.h"
#include "wk_usart.h"
#include "wk_usb_otgfs.h"
#include "wk_system.h"
#include "freertos_app.h"

/* private includes ----------------------------------------------------------*/
/* add user code begin private includes */
#include "tf_info.h"
#include "cdc_vcp.h"
#include "soft_i2c.h"
#include "hal_i2c.h"
#include <stdio.h>

/* add user code end private includes */

/* private typedef -----------------------------------------------------------*/
/* add user code begin private typedef */

/* add user code end private typedef */

/* private define ------------------------------------------------------------*/
/* add user code begin private define */
#define TF_STORAGE_ONLY 0
#define CC_BENCH_ONLY 0  /* Disconnect aircraft SCL/SDA before using AT32 as master. */

/* add user code end private define */

/* private macro -------------------------------------------------------------*/
/* add user code begin private macro */

/* add user code end private macro */

/* private variables ---------------------------------------------------------*/
/* add user code begin private variables */

/* add user code end private variables */

/* private function prototypes --------------------------------------------*/
/* add user code begin function prototypes */

/* add user code end function prototypes */

/* private user code ---------------------------------------------------------*/
/* add user code begin 0 */

/* add user code end 0 */

/**
  * @brief main function.
  * @param  none
  * @retval none
  */
int main(void)
{
  /* add user code begin 1 */

  /* add user code end 1 */

  /* system clock config. */
  wk_system_clock_config();

  /* config periph clock. */
#if TF_STORAGE_ONLY || CC_BENCH_ONLY
  crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);
#else
  wk_periph_clock_config();
#endif

  /* Make startup visible even if the timebase or USB initialization stalls. */
  wk_usart1_init();
  printf("PA9: USART1 ready 115200\r\n");

  /* nvic config. */
  wk_nvic_config();

  /* timebase config for
     void wk_delay_ms(uint32_t delay); */
  wk_timebase_init();
#if !CC_BENCH_ONLY && !TF_STORAGE_ONLY
  wk_cc_monitor_init();
#endif

  /* One reset pulse to the DJI CC NRST pin after each system reset. */
  wk_cc_nrst_boot();

#if CC_BENCH_ONLY
  {
    unsigned scl, sda, nrst;
    uint8_t data[4];
    uint8_t result;
    wk_delay_ms(100);
    SoftI2C_Init();
    scl = gpio_input_data_bit_read(SOFT_I2C_SCL_PORT, SOFT_I2C_SCL_PIN) == SET;
    sda = gpio_input_data_bit_read(SOFT_I2C_SDA_PORT, SOFT_I2C_SDA_PIN) == SET;
    nrst = gpio_input_data_bit_read(GPIOA, CC_NRST_PIN) == SET;
    printf("CC bench: NRST=%u SCL=%u SDA=%u\r\n", nrst, scl, sda);
    if (nrst && scl && sda) {
      result = SoftI2C_Read(SDK_CC_ADDRESS_7BIT, 0x00, data, sizeof(data));
      if (result == SOFT_I2C_OK) {
        printf("CC 0x2A reg 0x00: 32 bits (wire order) %02X %02X %02X %02X\r\n",
               (unsigned)data[0], (unsigned)data[1], (unsigned)data[2], (unsigned)data[3]);
      } else if (result == SOFT_I2C_ERR_REGISTER_NACK) {
        printf("CC 0x2A: register 0x00 NACK\r\n");
      } else if (result == SOFT_I2C_ERR_READ_ADDR_NACK) {
        printf("CC 0x2A: read address NACK\r\n");
      } else {
        printf("CC 0x2A: write address NACK\r\n");
      }
    } else {
      printf("CC probe skipped: reset or bus held low\r\n");
    }

    /* Repeat only the address phase for scope triggering. */
    for (;;) {
      wk_delay_ms(1000);
      if (gpio_input_data_bit_read(GPIOA, CC_NRST_PIN) != SET ||
          gpio_input_data_bit_read(SOFT_I2C_SCL_PORT, SOFT_I2C_SCL_PIN) != SET ||
          gpio_input_data_bit_read(SOFT_I2C_SDA_PORT, SOFT_I2C_SDA_PIN) != SET) {
        printf("CC scope: skipped, reset or bus held low\r\n");
        continue;
      }
      printf("CC scope: 0x2A %s\r\n",
             SoftI2C_IsDeviceReady(SDK_CC_ADDRESS_7BIT) ? "ACK" : "NACK");
    }
  }
#else

#if !TF_STORAGE_ONLY
  printf("PA9: CC reset done, starting USB2\r\n");
  /* init usart2 function. */
  wk_usart2_init();

  /* init acc function. */
  wk_acc_init();

  /* init usb_otgfs2 function. */
  wk_usb_otgfs2_init();
  if (!CdcVcp_Init()) {
    printf("PSDK: OTGFS2 device mode failed\r\n");
    for (;;) { __WFI(); }
  }
  printf("PSDK: USB attached at %lu ms (OTGFS2 VCOM 2CA3:F002)\r\n",
         (unsigned long)wk_timebase_get());

  /* init spi1 function. */
  wk_spi1_init();
#endif


  /* add user code begin 2 */
#if TF_STORAGE_ONLY
  printf("PA9 boot - TF storage only\r\n");
  Tf_MountAndList();
#else
  printf("PA9 boot - PSDK USB\r\n");
#endif
  /* add user code end 2 */

  /* init freertos function. */
#if !TF_STORAGE_ONLY
  wk_freertos_init();
#endif

  while(1)
  {
    /* add user code begin 3 */

    /* add user code end 3 */
  }
#endif /* CC_BENCH_ONLY */
}

  /* add user code begin 4 */

  /* add user code end 4 */
