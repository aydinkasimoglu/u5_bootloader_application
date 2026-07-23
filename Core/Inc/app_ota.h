#ifndef APP_OTA_H
#define APP_OTA_H

#include <stdbool.h>
#include <stdint.h>

void app_ota_request(void);
void app_ota_tick(void);
bool app_ota_is_busy(void);
void app_ota_commit_and_reset(uint32_t new_size, uint32_t new_crc, uint32_t new_version);

#endif /* APP_OTA_H */