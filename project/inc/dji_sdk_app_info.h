/**
 * DJI developer application identity.
 * Fill these in from https://developer.dji.com/user/apps/#all
 * before connecting the payload to an aircraft. Leave the placeholder
 * text in place until the real values are ready: the firmware still
 * enumerates USB, and skips DjiCore_Init.
 *
 * Limits: app name < 32, app id <= 16, app key <= 32,
 * license <= 512, developer account < 64.
 */
#ifndef DJI_SDK_APP_INFO_H
#define DJI_SDK_APP_INFO_H

#define USER_APP_NAME               "CH4 SCAN"
#define USER_APP_ID                 "204495"
#define USER_APP_KEY                "f28db0380`43088ae11314e0af4e725e"
#define USER_APP_LICENSE            "aPtMmZnFCOsP3X58I/5u6V3t4/M0GOsbZXrxsIhh1t7+AGSaINWcboCgEXuJh01/jVL0kGpvQNvV05hesMu0H10jXqxo6iYwozfhI2DDj8Ck7laSb33s4BUrpjmvpV8mimELzKC5j6NqlKrcoN7FAftdKRAtwrJuRcjn6cwqiaMrztqPLYVmojRt6L+kh8ZZX0M1e3EcXasJLERGOX9FY1/QxP+Bq90SmCL67AB+m1yqZow8ootgXok3aEKwDmVLSmO+gUKm9wwbuG6QoYF0xl4sOY+WeCXSJUtRyVQ3MGX/pO6bcbya0JVxMZK118lFvq19ltUkih7fM7eJ5Vt+6Q=="
#define USER_DEVELOPER_ACCOUNT      "1669672908@qq.com"
#define USER_BAUD_RATE              "460800"

#endif
