#ifndef FLASH_OPERATIONS_H
#define FLASH_OPERATIONS_H

#include "app_header.h"

#include <stdint.h>

#include "main.h"

/* --- Header Operations --- */
void AppHeader_Read(app_header_t *header);

void AppHeader_Erase(void);

void AppHeader_Write(const app_header_t *header);

/* --- OTA Flash Operations --- */
HAL_StatusTypeDef OTA_Erase_Bank2(uint32_t file_size);

HAL_StatusTypeDef OTA_Write_Chunk(uint32_t offset, uint8_t *data, uint16_t length);

#endif /* FLASH_OPERATIONS_H */