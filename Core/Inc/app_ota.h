#ifndef APP_OTA_H
#define APP_OTA_H

#include <stdint.h>

void EnableOTARequest(uint32_t new_size, uint32_t new_crc, uint32_t new_version);

#endif