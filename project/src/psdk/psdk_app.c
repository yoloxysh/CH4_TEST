#include "psdk_app.h"
#include "psdk_widget.h"
#include "psdk_data.h"
#include "hal_uart.h"
#include "osal.h"
#include "cdc_vcp.h"
#include "wk_usart.h"
#include "dji_sdk_app_info.h"
#include "dji_core.h"
#include "dji_logger.h"
#include <string.h>

#define PSDK_MIN(a, b) (((a) < (b)) ? (a) : (b))

static uint8_t CredentialsReady(void)
{
    if ((strcmp(USER_APP_NAME, "your_app_name") == 0) ||
        (strcmp(USER_APP_ID, "your_app_id") == 0) ||
        (strcmp(USER_APP_KEY, "your_app_key") == 0) ||
        (strcmp(USER_APP_LICENSE, "your_app_license") == 0) ||
        (strcmp(USER_DEVELOPER_ACCOUNT, "your_developer_account") == 0)) {
        return 0U;
    }
    return 1U;
}

static T_DjiReturnCode FillUserInfo(T_DjiUserInfo *userInfo)
{
    memset(userInfo, 0, sizeof(*userInfo));
    if ((strlen(USER_APP_NAME) >= sizeof(userInfo->appName)) ||
        (strlen(USER_APP_ID) > sizeof(userInfo->appId)) ||
        (strlen(USER_APP_KEY) > sizeof(userInfo->appKey)) ||
        (strlen(USER_APP_LICENSE) > sizeof(userInfo->appLicense)) ||
        (strlen(USER_DEVELOPER_ACCOUNT) >= sizeof(userInfo->developerAccount)) ||
        (strlen(USER_BAUD_RATE) > sizeof(userInfo->baudRate))) {
        return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
    }

    strncpy(userInfo->appName, USER_APP_NAME, sizeof(userInfo->appName) - 1U);
    memcpy(userInfo->appId, USER_APP_ID, PSDK_MIN(sizeof(userInfo->appId), strlen(USER_APP_ID)));
    memcpy(userInfo->appKey, USER_APP_KEY, PSDK_MIN(sizeof(userInfo->appKey), strlen(USER_APP_KEY)));
    memcpy(userInfo->appLicense, USER_APP_LICENSE, PSDK_MIN(sizeof(userInfo->appLicense), strlen(USER_APP_LICENSE)));
    memcpy(userInfo->baudRate, USER_BAUD_RATE, PSDK_MIN(sizeof(userInfo->baudRate), strlen(USER_BAUD_RATE)));
    strncpy(userInfo->developerAccount, USER_DEVELOPER_ACCOUNT, sizeof(userInfo->developerAccount) - 1U);
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static T_DjiReturnCode PrintConsole(const uint8_t *data, uint16_t dataLen)
{
    uint16_t i;

    for (i = 0U; i < dataLen; i++) {
        while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET) {
        }
        usart_data_transmit(USART1, data[i]);
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

void Psdk_Start(void *argument)
{
    T_DjiReturnCode returnCode;

    (void)argument;
    T_DjiUserInfo userInfo;
    T_DjiOsalHandler osalHandler = {
        .TaskCreate = Osal_TaskCreate,
        .TaskDestroy = Osal_TaskDestroy,
        .TaskSleepMs = Osal_TaskSleepMs,
        .MutexCreate = Osal_MutexCreate,
        .MutexDestroy = Osal_MutexDestroy,
        .MutexLock = Osal_MutexLock,
        .MutexUnlock = Osal_MutexUnlock,
        .SemaphoreCreate = Osal_SemaphoreCreate,
        .SemaphoreDestroy = Osal_SemaphoreDestroy,
        .SemaphoreWait = Osal_SemaphoreWait,
        .SemaphoreTimedWait = Osal_SemaphoreTimedWait,
        .SemaphorePost = Osal_SemaphorePost,
        .Malloc = Osal_Malloc,
        .Free = Osal_Free,
        .GetTimeMs = Osal_GetTimeMs,
        .GetTimeUs = Osal_GetTimeUs,
        .GetRandomNum = Osal_GetRandomNum,
    };
    T_DjiLoggerConsole console = {
        .func = PrintConsole,
        .consoleLevel = DJI_LOGGER_CONSOLE_LOG_LEVEL_INFO,
        .isSupportColor = false,
    };
    T_DjiHalUartHandler uartHandler = {
        .UartInit = HalUart_Init,
        .UartDeInit = HalUart_DeInit,
        .UartWriteData = HalUart_WriteData,
        .UartReadData = HalUart_ReadData,
        .UartGetStatus = HalUart_GetStatus,
        .UartGetDeviceInfo = HalUart_GetDeviceInfo,
    };
    T_DjiFirmwareVersion firmwareVersion = {
        .majorVersion = 1,
        .minorVersion = 0,
        .modifyVersion = 0,
        .debugVersion = 1,
    };

    if (CdcVcp_Init() == 0U) {
        goto failed;
    }

    returnCode = DjiPlatform_RegOsalHandler(&osalHandler);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        goto failed;
    }
    returnCode = DjiPlatform_RegHalUartHandler(&uartHandler);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        goto failed;
    }
    returnCode = DjiLogger_AddConsole(&console);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        goto failed;
    }

    if (CredentialsReady() == 0U) {
        USER_LOG_ERROR("Fill Core/Inc/dji_sdk_app_info.h before aircraft bind.");
        while (1) {
            Osal_TaskSleepMs(1000);
        }
    }

    returnCode = FillUserInfo(&userInfo);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        USER_LOG_ERROR("user info length error");
        goto failed;
    }

    DjiCore_SetFirmwareVersion(firmwareVersion);
    DjiCore_SetSerialNumber("CH4PSDK0001");

    returnCode = DjiCore_Init(&userInfo);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        USER_LOG_ERROR("core init error");
        goto failed;
    }

    DjiCore_SetAlias("CH4");
    if (PsdkWidget_Start() != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        USER_LOG_ERROR("widget start error");
    }
    if (PsdkData_Start() != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        USER_LOG_ERROR("data channel start error");
    }
    if (DjiCore_ApplicationStart() != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        USER_LOG_ERROR("application start error");
        goto failed;
    }

    USER_LOG_INFO("PSDK started");
    while (1) {
        Osal_TaskSleepMs(1000);
    }

failed:
    while (1) {
        Osal_TaskSleepMs(1000);
    }
}
