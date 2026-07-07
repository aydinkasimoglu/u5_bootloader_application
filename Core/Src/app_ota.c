#include "app_ota.h"

#include "app_header.h"
#include "main.h"
#include "flash_operations.h"

void EnableOTARequest(
    const uint32_t new_size,
    const uint32_t new_crc,
    const uint32_t new_version
) {
    const app_header_t header =
    {
        .ota_flag = OTA_FLAG_PENDING,
        .magic    = APP_HEADER_MAGIC,
        .size     = new_size,
        .crc      = new_crc,
        .version  = new_version,
    };

    if (OTA_Write_Header(&header) != HAL_OK)
    {
        Error_Handler();
    }

    NVIC_SystemReset();
}
