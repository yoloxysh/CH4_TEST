#include "hal_uart.h"
#include "cdc_vcp.h"
#include "dji_platform.h"

#define USB_UART_VID 0x2CA3U
#define USB_UART_PID 0xF002U

typedef struct {
    E_DjiHalUartNum uartNum;
} T_UartHandleStruct;

T_DjiReturnCode HalUart_Init(E_DjiHalUartNum uartNum, uint32_t baudRate, T_DjiUartHandle *uartHandle)
{
    T_UartHandleStruct *handle;

    (void)baudRate;
    handle = DjiPlatform_GetOsalHandler()->Malloc(sizeof(T_UartHandleStruct));
    if (handle == NULL) {
        return DJI_ERROR_SYSTEM_MODULE_CODE_MEMORY_ALLOC_FAILED;
    }
    handle->uartNum = uartNum;
    *uartHandle = handle;
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode HalUart_DeInit(T_DjiUartHandle uartHandle)
{
    DjiPlatform_GetOsalHandler()->Free(uartHandle);
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode HalUart_WriteData(T_DjiUartHandle uartHandle, const uint8_t *buf, uint32_t len, uint32_t *realLen)
{
    T_UartHandleStruct *handle = (T_UartHandleStruct *)uartHandle;

    if ((handle == NULL) || (handle->uartNum != DJI_HAL_UART_NUM_0)) {
        *realLen = 0U;
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }
    *realLen = CdcVcp_Write(buf, len);
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode HalUart_ReadData(T_DjiUartHandle uartHandle, uint8_t *buf, uint32_t len, uint32_t *realLen)
{
    T_UartHandleStruct *handle = (T_UartHandleStruct *)uartHandle;

    if ((handle == NULL) || (handle->uartNum != DJI_HAL_UART_NUM_0)) {
        *realLen = 0U;
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }
    *realLen = CdcVcp_Read(buf, len);
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode HalUart_GetStatus(E_DjiHalUartNum uartNum, T_DjiUartStatus *status)
{
    if (status == NULL) {
        return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
    }
    status->isConnect = ((uartNum == DJI_HAL_UART_NUM_0) && (CdcVcp_IsConfigured() != 0U)) ? true : false;
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode HalUart_GetDeviceInfo(T_DjiHalUartDeviceInfo *deviceInfo)
{
    if (deviceInfo == NULL) {
        return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
    }
    deviceInfo->vid = USB_UART_VID;
    deviceInfo->pid = USB_UART_PID;
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}
