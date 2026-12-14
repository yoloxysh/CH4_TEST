/* add user code begin Header */
/**
  **************************************************************************
  * @file     wk_usart.c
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
#include "wk_usart.h"

/* add user code begin 0 */

/* add user code end 0 */

/**
  * @brief  init usart1 function
  * @param  none
  * @retval none
  */
void wk_usart1_init(void)
{
  /* add user code begin usart1_init 0 */

  /* add user code end usart1_init 0 */

  gpio_init_type gpio_init_struct;
  gpio_default_para_init(&gpio_init_struct);

  /* add user code begin usart1_init 1 */

  /* add user code end usart1_init 1 */

  /* configure the TX pin */
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE9, GPIO_MUX_7);
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_pins = GPIO_PINS_9;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init(GPIOA, &gpio_init_struct);

  /* configure the RX pin */
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE10, GPIO_MUX_7);
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_pins = GPIO_PINS_10;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init(GPIOA, &gpio_init_struct);

  /* configure param */
  usart_init(USART1, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
  usart_transmitter_enable(USART1, TRUE);
  usart_receiver_enable(USART1, TRUE);
  usart_parity_selection_config(USART1, USART_PARITY_NONE);

  usart_hardware_flow_control_set(USART1, USART_HARDWARE_FLOW_NONE);

  /* add user code begin usart1_init 2 */

  /* add user code end usart1_init 2 */

  usart_enable(USART1, TRUE);

  /* add user code begin usart1_init 3 */

  /* add user code end usart1_init 3 */
}

/**
  * @brief  init usart2 function
  * @param  none
  * @retval none
  */
void wk_usart2_init(void)
{
  /* add user code begin usart2_init 0 */

  /* add user code end usart2_init 0 */

  gpio_init_type gpio_init_struct;
  gpio_default_para_init(&gpio_init_struct);

  /* add user code begin usart2_init 1 */

  /* add user code end usart2_init 1 */

  /* configure the TX pin */
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE2, GPIO_MUX_7);
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_pins = GPIO_PINS_2;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init(GPIOA, &gpio_init_struct);

  /* configure the RX pin */
  gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE3, GPIO_MUX_7);
  gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
  gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
  gpio_init_struct.gpio_mode = GPIO_MODE_MUX;
  gpio_init_struct.gpio_pins = GPIO_PINS_3;
  gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
  gpio_init(GPIOA, &gpio_init_struct);

  /* configure param */
  usart_init(USART2, 115200, USART_DATA_8BITS, USART_STOP_1_BIT);
  usart_transmitter_enable(USART2, TRUE);
  usart_receiver_enable(USART2, TRUE);
  usart_parity_selection_config(USART2, USART_PARITY_NONE);

  usart_hardware_flow_control_set(USART2, USART_HARDWARE_FLOW_NONE);

  /* add user code begin usart2_init 2 */

  /* add user code end usart2_init 2 */

  usart_enable(USART2, TRUE);

  /* add user code begin usart2_init 3 */

  /* add user code end usart2_init 3 */
}

/* add user code begin 1 */
#include <stdio.h>
#pragma import(__use_no_semihosting)

enum { USART_LOG_CAP = 8192 };
static char usart_log[USART_LOG_CAP];
static unsigned usart_log_len;
static int usart_log_truncated;

const char *wk_usart_log_data(void)
{
  return usart_log;
}

unsigned wk_usart_log_length(void)
{
  return usart_log_len;
}

int wk_usart_log_truncated(void)
{
  return usart_log_truncated;
}

int fputc(int ch, FILE *stream)
{
  (void)stream;
  if (!USART1->ctrl1_bit.uen) {
    return EOF;
  }
  while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET) {
  }
  usart_data_transmit(USART1, (uint8_t)ch);
  if (usart_log_len < USART_LOG_CAP) {
    usart_log[usart_log_len++] = (char)ch;
  } else {
    usart_log_truncated = 1;
  }
  return (unsigned char)ch;
}

#if !defined(__MICROLIB)
#include <rt_sys.h>
#include <string.h>

enum { CONSOLE_INPUT, CONSOLE_OUTPUT, CONSOLE_ERROR };
const char __stdin_name[] = ":stdin";
const char __stdout_name[] = ":stdout";
const char __stderr_name[] = ":stderr";

FILEHANDLE _sys_open(const char *name, int mode)
{
  (void)mode;
  if (strcmp(name, __stdin_name) == 0) return CONSOLE_INPUT;
  if (strcmp(name, __stdout_name) == 0) return CONSOLE_OUTPUT;
  if (strcmp(name, __stderr_name) == 0) return CONSOLE_ERROR;
  return -1;
}

int _sys_istty(FILEHANDLE handle)
{
  return handle >= CONSOLE_INPUT && handle <= CONSOLE_ERROR;
}

int _sys_close(FILEHANDLE handle)
{
  return _sys_istty(handle) ? 0 : -1;
}

int _sys_write(FILEHANDLE handle, const unsigned char *buf, unsigned len, int mode)
{
  unsigned i;
  (void)mode;
  if (handle != CONSOLE_OUTPUT && handle != CONSOLE_ERROR) return -1;
  for (i = 0; i < len; i++) {
    if (fputc(buf[i], handle == CONSOLE_ERROR ? stderr : stdout) == EOF) return i ? (int)(len - i) : -1;
  }
  return 0;
}

int _sys_read(FILEHANDLE handle, unsigned char *buf, unsigned len, int mode)
{
  (void)buf;
  (void)mode;
  /* No interactive stdin. Report EOF using the ARMCC runtime convention. */
  return handle == CONSOLE_INPUT ? (int)(0x80000000U | len) : -1;
}

int _sys_seek(FILEHANDLE handle, long pos)
{
  (void)handle;
  (void)pos;
  return -1;
}

long _sys_flen(FILEHANDLE handle)
{
  (void)handle;
  return -1;
}

int _sys_ensure(FILEHANDLE handle)
{
  return _sys_istty(handle) ? 0 : -1;
}

char *_sys_command_string(char *cmd, int len)
{
  (void)cmd;
  (void)len;
  return NULL;
}

void _ttywrch(int ch)
{
  (void)fputc(ch, stderr);
}

void _sys_exit(int status)
{
  (void)status;
  for (;;) {
    __WFI();
  }
}
#endif

/* add user code end 1 */
