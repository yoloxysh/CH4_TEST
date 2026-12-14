#include "hal_uart.h"
#include "cdc_vcp.h"
#include "wk_system.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>
#include "dji_platform.h"

#define USB_UART_VID 0x2CA3U
#define USB_UART_PID 0xF002U

/* Buffer the retry window so PA9 logging cannot stall the USB callbacks. */
#define INIT_SECONDS 16U
typedef struct {
    uint32_t requested, queued, received, emptyReads, otherUart;
} T_InitTraffic;

static T_InitTraffic s_traffic[INIT_SECONDS];
static uint32_t s_firstMs;
static volatile uint8_t s_recording;

/* Record HAL calls, not protocol frames. Never print the payload itself. */
#define TRACE_CAPACITY 512U
typedef struct {
    uint32_t fingerprint;
    uint16_t ms;
    uint16_t length;
} T_Transfer;

static T_Transfer s_trace[TRACE_CAPACITY];
static unsigned s_count, s_overflow;

static void TraceTransfer(const uint8_t *tx, uint32_t length)
{
    uint32_t elapsed = wk_timebase_get() - s_firstMs;
    uint32_t hash = 0U;
    uint32_t i;
    if (!s_recording || elapsed >= INIT_SECONDS * 1000U) {
        return;
    }
    if (tx != NULL) {
        hash = 2166136261U;
        for (i = 0U; i < length; ++i) {
            hash = (hash ^ tx[i]) * 16777619U;
        }
        if (!hash) {
            hash = 1U;
        }
    }
    taskENTER_CRITICAL();
    if (s_recording) {
        if (s_count < TRACE_CAPACITY) {
            T_Transfer *event = &s_trace[s_count++];
            event->ms = (uint16_t)elapsed;
            event->length = (uint16_t)length;
            event->fingerprint = hash;
        } else {
            ++s_overflow;
        }
    }
    taskEXIT_CRITICAL();
}

void HalUart_MarkRetry(void)
{
    TraceTransfer(NULL, 0U);
}

static void PrintRetryTrace(void)
{
    unsigned i, j;
    printf("PSDK: trace events=%u overflow=%u\r\n", s_count, s_overflow);
    for (i = 0U; i < s_count; ++i) {
        const T_Transfer *marker = &s_trace[i];
        if (marker->length != 0U) {
            continue;
        }
        printf("PSDK: retry +%ums (delta_ms direction:bytes TX_hash)\r\n", (unsigned)marker->ms);
        for (j = 0U; j < s_count; ++j) {
            const T_Transfer *event = &s_trace[j];
            int delta = (int)event->ms - (int)marker->ms;
            if (event->length == 0U || delta < -100 || delta > 200) {
                continue;
            }
            if (event->fingerprint) {
                printf("  %d TX:%u %08lX\r\n", delta, (unsigned)event->length,
                       (unsigned long)event->fingerprint);
            } else {
                printf("  %d RX:%u\r\n", delta, (unsigned)event->length);
            }
        }
    }
}

void HalUart_StartInitStats(void)
{
    memset(s_traffic, 0, sizeof(s_traffic));
    s_count = s_overflow = 0U;
    s_firstMs = wk_timebase_get();
    s_recording = 1U;
}

static T_InitTraffic *InitTraffic(void)
{
    uint32_t second;
    if (!s_recording) {
        return NULL;
    }
    second = (wk_timebase_get() - s_firstMs) / 1000U;
    return second < INIT_SECONDS ? &s_traffic[second] : NULL;
}

void HalUart_PrintInitStats(void)
{
    unsigned i;
    s_recording = 0U;
    PrintRetryTrace();
    for (i = 0U; i < INIT_SECONDS; ++i) {
        const T_InitTraffic *t = &s_traffic[i];
        if (t->requested || t->received || t->emptyReads || t->otherUart) {
            printf("PSDK: HAL +%us tx=%lu/%lu rx=%lu empty=%lu other_uart=%lu\r\n",
                   i, (unsigned long)t->queued, (unsigned long)t->requested,
                   (unsigned long)t->received, (unsigned long)t->emptyReads,
                   (unsigned long)t->otherUart);
        }
    }
}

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
    T_InitTraffic *stats = InitTraffic();

    if ((handle == NULL) || (handle->uartNum != DJI_HAL_UART_NUM_0)) {
        if (stats) {
            ++stats->otherUart;
        }
        *realLen = 0U;
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }
    *realLen = CdcVcp_Write(buf, len);
    if (s_recording && *realLen) {
        TraceTransfer(buf, *realLen);
    }
    if (stats) {
        stats->requested += len;
        stats->queued += *realLen;
    }
    if (*realLen != len) {
        return DJI_ERROR_SYSTEM_MODULE_CODE_UNKNOWN;
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode HalUart_ReadData(T_DjiUartHandle uartHandle, uint8_t *buf, uint32_t len, uint32_t *realLen)
{
    T_UartHandleStruct *handle = (T_UartHandleStruct *)uartHandle;
    T_InitTraffic *stats = InitTraffic();

    if ((handle == NULL) || (handle->uartNum != DJI_HAL_UART_NUM_0)) {
        if (stats) {
            ++stats->otherUart;
        }
        *realLen = 0U;
        return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
    }
    *realLen = CdcVcp_Read(buf, len);
    if (s_recording && *realLen) {
        TraceTransfer(NULL, *realLen);
    }
    if (stats) {
        stats->received += *realLen;
        if (*realLen == 0U) {
            ++stats->emptyReads;
        }
    }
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
