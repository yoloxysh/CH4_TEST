/* add user code begin Header */
/**
  **************************************************************************
  * @file     wk_i2c.h
  * @brief    header file of work bench config
  **************************************************************************
  *
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  * SPDX-License-Identifier: BSD-3-Clause
  *
  **************************************************************************
  */
/* add user code end Header */

/* define to prevent recursive inclusion -----------------------------------*/
#ifndef __WK_I2C_H
#define __WK_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

/* includes -----------------------------------------------------------------------*/
#include "at32f435_437_wk_config.h"

/* private includes -------------------------------------------------------------*/
/* add user code begin private includes */

/* add user code end private includes */

/* exported types -------------------------------------------------------------*/
/* add user code begin exported types */

/* add user code end exported types */

/* exported constants --------------------------------------------------------*/
/* add user code begin exported constants */

/* add user code end exported constants */

/* exported macro ------------------------------------------------------------*/
/* add user code begin exported macro */

/* add user code end exported macro */

/* exported functions ------------------------------------------------------- */

  /* init i2c2 function. PA0 = SCL, PA1 = SDA. */
  void wk_i2c2_init(void);

/* add user code begin exported functions */
#define CC_NRST_PIN                      GPIO_PINS_4

void wk_cc_nrst_boot(void);
void wk_cc_nrst_release(void);
void wk_cc_nrst_reset(void);
void wk_cc_monitor_init(void);
void wk_cc_monitor_print(void);
/* add user code end exported functions */

#ifdef __cplusplus
}
#endif

#endif
