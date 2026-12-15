#include "psdk_app.h"
#include "psdk_widget.h"
#include "psdk_data.h"
#include "hal_uart.h"
#include "osal.h"
#include "cdc_vcp.h"
#include "wk_usart.h"
#include "wk_i2c.h"
#include "wk_system.h"
#include "dji_sdk_app_info.h"
#include "dji_core.h"
#include "dji_aircraft_info.h"
#include "dji_fc_subscription.h"
#include "dji_logger.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PSDK_MIN(a, b) (((a) < (b)) ? (a) : (b))

static uint8_t AppKeyIsHex(void)
{
    const char *key = USER_APP_KEY;
    unsigned i;

    for (i = 0U; key[i] != '\0'; ++i) {
        char ch = key[i];
        if ((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F')) {
            continue;
        }
        printf("PSDK: app key byte %u is not hexadecimal\r\n", i);
        return 0U;
    }
    if (i == 0U || i > 32U) {
        printf("PSDK: app key length is %u, limit 32\r\n", i);
        return 0U;
    }
    return 1U;
}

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
    static const char retry[] = "Command async send retry";
    uint16_t i;

    /* The console buffer is length-delimited, not necessarily terminated. */
    for (i = 0U; i + sizeof(retry) - 1U <= dataLen; ++i) {
        if (memcmp(data + i, retry, sizeof(retry) - 1U) == 0) {
            HalUart_MarkRetry();
            break;
        }
    }
    for (i = 0U; i < dataLen; i++) {
        while (usart_flag_get(USART1, USART_TDBE_FLAG) == RESET) {
        }
        usart_data_transmit(USART1, data[i]);
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static int32_t Tenths(float value)
{
    return (int32_t)(value * 10.0f);
}

static void PrintSignedTenths(float value)
{
    int32_t scaled = Tenths(value);
    int32_t whole = scaled / 10;
    int32_t fraction = scaled % 10;

    if (fraction < 0) {
        fraction = -fraction;
    }
    if (scaled < 0 && whole == 0) {
        printf("-0.%ld", (long)fraction);
    } else {
        printf("%ld.%ld", (long)whole, (long)fraction);
    }
}

static void PrintAttitude(void)
{
    T_DjiFcSubscriptionQuaternion quaternion;
    T_DjiReturnCode rc;
    float pitch;
    float roll;
    float yaw;
    const float radToDeg = 57.2957795f;

    rc = DjiFcSubscription_GetLatestValueOfTopic(DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION,
                                                 (uint8_t *)&quaternion, sizeof(quaternion), NULL);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("ATT: read failed 0x%08lX\r\n", (unsigned long)rc);
        return;
    }

    /* Body FRD to ground NED, Hamilton quaternion, same conversion as the PSDK sample. */
    pitch = asinf(-2.0f * quaternion.q1 * quaternion.q3 + 2.0f * quaternion.q0 * quaternion.q2) * radToDeg;
    roll = atan2f(2.0f * quaternion.q2 * quaternion.q3 + 2.0f * quaternion.q0 * quaternion.q1,
                  -2.0f * quaternion.q1 * quaternion.q1 - 2.0f * quaternion.q2 * quaternion.q2 + 1.0f) * radToDeg;
    yaw = atan2f(2.0f * quaternion.q1 * quaternion.q2 + 2.0f * quaternion.q0 * quaternion.q3,
                 -2.0f * quaternion.q2 * quaternion.q2 - 2.0f * quaternion.q3 * quaternion.q3 + 1.0f) * radToDeg;

    printf("ATT: pitch=");
    PrintSignedTenths(pitch);
    printf(" roll=");
    PrintSignedTenths(roll);
    printf(" yaw=");
    PrintSignedTenths(yaw);
    printf(" deg\r\n");
}

static T_DjiReturnCode StartAttitude(void)
{
    T_DjiReturnCode rc = DjiFcSubscription_Init();

    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("ATT: subscription init failed 0x%08lX\r\n", (unsigned long)rc);
        return rc;
    }
    rc = DjiFcSubscription_SubscribeTopic(DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION,
                                          DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ, NULL);
    if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("ATT: subscribe failed 0x%08lX\r\n", (unsigned long)rc);
        return rc;
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static void PrintAircraftInfo(void)
{
    T_DjiAircraftInfoBaseInfo base;
    T_DjiAircraftVersion version;
    bool connected;
    T_DjiReturnCode rc = DjiAircraftInfo_GetBaseInfo(&base);
    if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("AIR: type=%u%s series=%u\r\n", (unsigned)base.aircraftType,
               base.aircraftType == DJI_AIRCRAFT_TYPE_M5TD ? " (Matrice 5TD)" : "",
               (unsigned)base.aircraftSeries);
        printf("AIR: port_type=%u%s mount=%u%s adapter=%u\r\n",
               (unsigned)base.mountPositionType,
               base.mountPositionType == DJI_MOUNT_POSITION_TYPE_EXTENSION_PORT_V3 ? " (E-Port V3)" : "",
               (unsigned)base.mountPosition,
               base.mountPosition == DJI_MOUNT_POSITION_EXTENSION_PORT_V3_NO2 ? " (E2)" : "",
               (unsigned)base.djiAdapterType);
    } else {
        printf("AIR: base info failed 0x%08lX\r\n", (unsigned long)rc);
    }
    rc = DjiAircraftInfo_GetAircraftVersion(&version);
    if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("AIR: aircraft version=%u.%u.%u.%u\r\n",
               (unsigned)version.majorVersion, (unsigned)version.minorVersion,
               (unsigned)version.modifyVersion, (unsigned)version.debugVersion);
    } else {
        printf("AIR: version failed 0x%08lX\r\n", (unsigned long)rc);
    }
    rc = DjiAircraftInfo_GetConnectionStatus(&connected);
    if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("AIR: payload link=%s\r\n", connected ? "connected" : "disconnected");
    } else {
        printf("AIR: connection status failed 0x%08lX\r\n", (unsigned long)rc);
    }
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
        .consoleLevel = DJI_LOGGER_CONSOLE_LOG_LEVEL_ERROR,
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

    while (!CdcVcp_IsConfigured()) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }


    returnCode = DjiPlatform_RegOsalHandler(&osalHandler);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: OSAL register failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    returnCode = DjiPlatform_RegHalUartHandler(&uartHandler);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: UART register failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    returnCode = DjiLogger_AddConsole(&console);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: logger register failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    if (CredentialsReady() == 0U || AppKeyIsHex() == 0U) {
        printf("PSDK: application identity is not usable\r\n");
        while (1) {
            Osal_TaskSleepMs(1000);
        }
    }

    returnCode = FillUserInfo(&userInfo);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: user info length error\r\n");
        goto failed;
    }

    returnCode = DjiCore_SetFirmwareVersion(firmwareVersion);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: set firmware version failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    returnCode = DjiCore_SetSerialNumber("CH4PSDK0001");
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: set serial failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    returnCode = DjiCore_Init(&userInfo);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: core init failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    PrintAircraftInfo();

    returnCode = DjiCore_SetAlias("CH4");
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: set alias failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }
    returnCode = PsdkWidget_Start();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: widget start failed 0x%08lX\r\n", (unsigned long)returnCode);
    }
    returnCode = PsdkData_Start();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: data channel start failed 0x%08lX\r\n", (unsigned long)returnCode);
    }
    returnCode = DjiCore_ApplicationStart();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        printf("PSDK: application start failed 0x%08lX\r\n", (unsigned long)returnCode);
        goto failed;
    }

    returnCode = StartAttitude();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        goto failed;
    }
    Osal_TaskSleepMs(300);
    PrintAttitude();
    while (1) {
        Osal_TaskSleepMs(1000);
        PrintAttitude();
    }

failed:
    printf("PSDK: stopped\r\n");
    while (1) {
        Osal_TaskSleepMs(5000);
    }
}
