#include "psdk_data.h"
#include "dji_low_speed_data_channel.h"
#include "dji_aircraft_info.h"
#include "dji_logger.h"

static T_DjiReturnCode Data_OnReceive(const uint8_t *data, uint16_t len)
{
    USER_LOG_INFO("low speed data %u bytes", len);
    (void)data;
    return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}

T_DjiReturnCode PsdkData_Start(void)
{
    T_DjiReturnCode returnCode;
    T_DjiAircraftInfoBaseInfo info;

    returnCode = DjiLowSpeedDataChannel_Init();
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        return returnCode;
    }

    returnCode = DjiLowSpeedDataChannel_RegRecvDataCallback(DJI_CHANNEL_ADDRESS_MASTER_RC_APP, Data_OnReceive);
    if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        return returnCode;
    }

    if (DjiAircraftInfo_GetBaseInfo(&info) == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {
        if (info.aircraftType == DJI_AIRCRAFT_TYPE_M5TD) {
            returnCode = DjiLowSpeedDataChannel_RegRecvDataCallback(DJI_CHANNEL_ADDRESS_CLOUD_API, Data_OnReceive);
        }
    }
    return returnCode;
}
