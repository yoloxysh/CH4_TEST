#include "psdk_widget.h"
#include "dji_widget.h"
#include "dji_platform.h"
#include "dji_logger.h"
#include <string.h>

static const char s_widgetJson[] =
    "{"
    "\"version\":{\"major\":1,\"minor\":0},"
    "\"main_interface\":{"
    "\"floating_window\":{\"is_enable\":true},"
    "\"widget_list\":[{"
    "\"widget_index\":0,"
    "\"widget_type\":\"button\","
    "\"widget_name\":\"Measure\","
    "\"icon_file_set\":{"
    "\"icon_file_name_selected\":\"icon_button.png\","
    "\"icon_file_name_unselected\":\"icon_button.png\""
    "}}]}}";

static const uint8_t s_iconPng[] = {
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
    0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x08, 0x02, 0x00, 0x00, 0x00, 0x90, 0x77, 0x53,
    0xDE, 0x00, 0x00, 0x00, 0x0C, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0xF8, 0xCF, 0xC0, 0x00,
    0x00, 0x03, 0x01, 0x01, 0x00, 0xC9, 0xFE, 0x92, 0xEF, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E,
    0x44, 0xAE, 0x42, 0x60, 0x82
};

static int32_t s_buttonValue;
static T_DjiTaskHandle s_widgetTask;

static T_DjiWidgetFileBinaryArray s_widgetFiles[] = {
    {(char *)"widget_config.json", sizeof(s_widgetJson) - 1U, (const uint8_t *)s_widgetJson},
    {(char *)"icon_button.png", sizeof(s_iconPng), s_iconPng},
};

static T_DjiReturnCode Widget_SetValue(E_DjiWidgetType widgetType, uint32_t index, int32_t value, void *userData)
{
    (void)widgetType;
    (void)userData;
    if (index == 0U) {
        s_buttonValue = value;
        USER_LOG_INFO("widget button %ld", (long)value);
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static T_DjiReturnCode Widget_GetValue(E_DjiWidgetType widgetType, uint32_t index, int32_t *value, void *userData)
{
    (void)widgetType;
    (void)userData;
    if ((index == 0U) && (value != NULL)) {
        *value = s_buttonValue;
    }
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

static const T_DjiWidgetHandlerListItem s_widgetHandlers[] = {
    {0, DJI_WIDGET_TYPE_BUTTON, Widget_SetValue, Widget_GetValue, NULL},
};

static void *Widget_Task(void *arg)
{
    T_DjiOsalHandler *osal = DjiPlatform_GetOsalHandler();
    char message[64];

    (void)arg;
    while (1) {
        strncpy(message, "CH4 payload\r\n", sizeof(message) - 1U);
        message[sizeof(message) - 1U] = '\0';
        DjiWidgetFloatingWindow_ShowMessage(message);
        osal->TaskSleepMs(1000);
    }
}

T_DjiReturnCode PsdkWidget_Start(void)
{
    T_DjiReturnCode returnCode;
    T_DjiWidgetBinaryArrayConfig config = {
        .binaryArrayCount = sizeof(s_widgetFiles) / sizeof(s_widgetFiles[0]),
        .fileBinaryArrayList = s_widgetFiles,
    };

    returnCode = DjiWidget_Init();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        return returnCode;
    }
    returnCode = DjiWidget_RegDefaultUiConfigByBinaryArray(&config);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        return returnCode;
    }
    returnCode = DjiWidget_RegHandlerList(s_widgetHandlers,
                                          sizeof(s_widgetHandlers) / sizeof(s_widgetHandlers[0]));
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        return returnCode;
    }
    return DjiPlatform_GetOsalHandler()->TaskCreate("widget", Widget_Task, 2048, NULL, &s_widgetTask);
}
