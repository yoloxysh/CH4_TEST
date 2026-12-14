#ifndef CDC_VCP_H
#define CDC_VCP_H

#include "at32f435_437.h"

uint8_t CdcVcp_Init(void);
uint8_t CdcVcp_IsConfigured(void);
void CdcVcp_PrintStatus(void);
uint32_t CdcVcp_Read(uint8_t *buf, uint32_t len);
uint32_t CdcVcp_Write(const uint8_t *buf, uint32_t len);
void CdcVcp_IrqHandler(void);

#endif
