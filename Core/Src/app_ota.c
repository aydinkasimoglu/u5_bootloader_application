#include "app_ota.h"

#include "app_header.h"
#include "main.h"
#include "flash_operations.h"

void EnableOTARequest(
    const uint32_t new_size,
    const uint32_t new_crc,
    const uint32_t new_version
) {
    app_header_t header;

    HAL_FLASH_Unlock();

    /* Read the current application header */
    AppHeader_Read(&header);

    /* Update with new OTA information */
    header.ota_flag = 1U;
    header.size     = new_size;
    header.crc      = new_crc;
    header.version  = new_version;

    /* Save it back to flash */
    AppHeader_Erase();
    AppHeader_Write(&header);

    HAL_FLASH_Lock();

    NVIC_SystemReset();
}