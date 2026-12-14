/* add user code begin Header */
/**
  **************************************************************************
  * @file     wk_i2c.c
  * @brief    work bench config program
  **************************************************************************
  *
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  * SPDX-License-Identifier: BSD-3-Clause
  *
  **************************************************************************
  */
/* add user code end Header */

/* Includes ------------------------------------------------------------------*/
#include "wk_i2c.h"
#include "wk_system.h"
#include "at32f435_437_scfg.h"
#include "soft_i2c.h"
#include "hal_i2c.h"
#include <stdio.h>

/* add user code begin 0 */

/* add user code end 0 */

/**
  * @brief  init i2c2 on PA0/PA1 and the CC reset pin on PA4.
  * @param  none
  * @retval none
  */
void wk_i2c2_init(void)
{
  /* add user code begin i2c2_init 0 */

  /* add user code end i2c2_init 0 */

  gpio_init_type gpio_init_struct;

  gpio_default_para_init(&gpio_init_struct);

  /* add user code begin i2c2_init 1 */

  /* add user code end i2c2_init 1 */

  /* I2C2 SCL = PA0 */
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE0, GPIO_MUX_4);
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
  gpio_init_struct.gpio_pull = GPIO_PULL_UP;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_pins = GPIO_PINS_0;
  gpio_init(GPIOA, &gpio_init_struct);

  /* I2C2 SDA = PA1 */
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE1, GPIO_MUX_4);
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
  gpio_init_struct.gpio_pull = GPIO_PULL_UP;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_pins = GPIO_PINS_1;
  gpio_init(GPIOA, &gpio_init_struct);

  i2c_init(I2C2, 0, 0xC0F03030);
  i2c_own_address1_set(I2C2, I2C_ADDRESS_MODE_7BIT, 0x0);
  i2c_ack_enable(I2C2, TRUE);
  i2c_clock_stretch_enable(I2C2, TRUE);
  i2c_general_call_enable(I2C2, FALSE);

  /* add user code begin i2c2_init 2 */

  /* add user code end i2c2_init 2 */

  i2c_enable(I2C2, TRUE);

  /* add user code begin i2c2_init 3 */
  wk_cc_nrst_boot();
  /* add user code end i2c2_init 3 */
}

void wk_cc_nrst_release(void)
{
  gpio_bits_set(GPIOA, CC_NRST_PIN);
}

void wk_cc_nrst_reset(void)
{
  gpio_bits_reset(GPIOA, CC_NRST_PIN);
  wk_delay_ms(50);
  gpio_bits_set(GPIOA, CC_NRST_PIN);
}

void wk_cc_nrst_boot(void)
{
  gpio_init_type gpio_init_struct;

  gpio_default_para_init(&gpio_init_struct);
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_pins = CC_NRST_PIN;
  gpio_bits_reset(GPIOA, CC_NRST_PIN);
  gpio_init(GPIOA, &gpio_init_struct);
  wk_cc_nrst_reset();
}

/* add user code begin 1 */

/* Passive PA0/PA1 tap. Decode only the first nine clocks after each START. */
typedef struct {
  uint32_t clocks, starts, stops, addresses, late;
  uint32_t cc_count, first_ms, in_reset;
  uint32_t response[2][2]; /* [write/read][ACK/NACK] */
  uint8_t last_address;
} cc_bus_stats;

static volatile cc_bus_stats bus;
static volatile uint8_t address_byte, bits_left;

void wk_cc_monitor_init(void)
{
  gpio_init_type pins;
  const uint32_t lines = EXINT_LINE_0 | EXINT_LINE_1;
  crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);
  gpio_default_para_init(&pins);
  pins.gpio_pins = SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN;
  pins.gpio_mode = GPIO_MODE_INPUT;
  pins.gpio_pull = GPIO_PULL_NONE;
  gpio_init(GPIOA, &pins);

  EXINT->inten &= ~lines;
  SCFG->exintc1_bit.exint0 = SCFG_PORT_SOURCE_GPIOA;
  SCFG->exintc1_bit.exint1 = SCFG_PORT_SOURCE_GPIOA;
  EXINT->polcfg1 |= lines;           /* Rising SCL and SDA. */
  EXINT->polcfg2 &= ~EXINT_LINE_0;
  EXINT->polcfg2 |= EXINT_LINE_1;    /* Falling SDA for START. */
  EXINT->intsts = lines;
  /* Equal priorities prevent the two decoders from preempting each other. */
  nvic_irq_enable(EXINT0_IRQn, 3, 0);
  nvic_irq_enable(EXINT1_IRQn, 3, 0);
  EXINT->inten |= lines;
}

void EXINT1_IRQHandler(void)
{
  uint32_t pins = GPIOA->idt;
  EXINT->intsts = EXINT_LINE_1;
  if (!(pins & SOFT_I2C_SCL_PIN)) {
    return;
  }
  if (pins & SOFT_I2C_SDA_PIN) {
    ++bus.stops;
    bits_left = 0;
  } else {
    ++bus.starts;
    address_byte = 0;
    bits_left = 9;
  }
}

void EXINT0_IRQHandler(void)
{
  uint32_t pins = GPIOA->idt;
  uint8_t sda = (pins & SOFT_I2C_SDA_PIN) != 0U;
  EXINT->intsts = EXINT_LINE_0;
  ++bus.clocks;
  if (!(pins & SOFT_I2C_SCL_PIN)) {
    ++bus.late;
    bits_left = 0;  /* Missed the high phase, wait for the next START. */
    return;
  }
  if (!bits_left) {
    return;
  }
  if (--bits_left != 0U) {
    address_byte = (uint8_t)((address_byte << 1) | sda);
    return;
  }
  ++bus.addresses;
  bus.last_address = address_byte >> 1;
  if (bus.last_address == SDK_CC_ADDRESS_7BIT) {
    if (bus.cc_count++ == 0U) {
      bus.first_ms = wk_timebase_get();
    }
    if (!(pins & CC_NRST_PIN)) {
      ++bus.in_reset;
    }
    ++bus.response[address_byte & 1U][sda];
  }
}

void wk_cc_monitor_print(void)
{
  uint32_t mask = __get_PRIMASK();
  cc_bus_stats snapshot;
  uint32_t pins;
  __disable_irq();
  snapshot = bus;
  pins = GPIOA->idt;
  __set_PRIMASK(mask);
  printf("I2C MON: t=%lu SCL=%u SDA=%u NRST=%u clk=%lu start=%lu stop=%lu addr=%lu last=0x%02X late=%lu\r\n",
         (unsigned long)wk_timebase_get(), (unsigned)!!(pins & SOFT_I2C_SCL_PIN),
         (unsigned)!!(pins & SOFT_I2C_SDA_PIN), (unsigned)!!(pins & CC_NRST_PIN),
         (unsigned long)snapshot.clocks, (unsigned long)snapshot.starts,
         (unsigned long)snapshot.stops, (unsigned long)snapshot.addresses,
         (unsigned)snapshot.last_address, (unsigned long)snapshot.late);
  printf("I2C MON: 0x2A count=%lu W_ACK=%lu W_NACK=%lu R_ACK=%lu R_NACK=%lu first_ms=%lu in_reset=%lu\r\n",
         (unsigned long)snapshot.cc_count,
         (unsigned long)snapshot.response[0][0], (unsigned long)snapshot.response[0][1],
         (unsigned long)snapshot.response[1][0], (unsigned long)snapshot.response[1][1],
         (unsigned long)snapshot.first_ms, (unsigned long)snapshot.in_reset);
}

/* add user code end 1 */
