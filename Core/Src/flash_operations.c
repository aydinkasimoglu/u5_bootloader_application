#include "flash_operations.h"

#include <stdalign.h>
#include <string.h>

#include "flash_layout.h"

#define APP_HEADER_WORD_COUNT ((uint32_t)(sizeof(app_header_t) / sizeof(uint32_t)))
#define FLASH_QUADWORD_WORD_COUNT 4U
#define APP_HEADER_PROGRAM_WORD_COUNT \
    ((((APP_HEADER_WORD_COUNT) + FLASH_QUADWORD_WORD_COUNT - 1U) / FLASH_QUADWORD_WORD_COUNT) * FLASH_QUADWORD_WORD_COUNT)

static uint32_t Flash_GetBank(uint32_t address)
{
    if (address < (FLASH_BASE + FLASH_BANK_SIZE))
    {
        return FLASH_BANK_1;
    }

    return FLASH_BANK_2;
}

static uint32_t Flash_GetPage(uint32_t address)
{
    uint32_t bank_base = FLASH_BASE;

    if (Flash_GetBank(address) == FLASH_BANK_2)
    {
        bank_base += FLASH_BANK_SIZE;
    }

    return (address - bank_base) / FLASH_PAGE_SIZE;
}

void AppHeader_Read(app_header_t *header)
{
    *header = *(const app_header_t *)APP_HEADER_ADDR;
}

void AppHeader_Erase(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t error;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks     = Flash_GetBank(APP_HEADER_ADDR);
    erase.Page      = Flash_GetPage(APP_HEADER_ADDR);
    erase.NbPages   = 1U;

    HAL_FLASHEx_Erase(&erase, &error);
}

void AppHeader_Write(const app_header_t *header)
{
    uint32_t program_words[APP_HEADER_PROGRAM_WORD_COUNT];

    memset(program_words, 0xFF, sizeof(program_words));
    memcpy(program_words, header, sizeof(*header));

    for (uint32_t i = 0U; i < APP_HEADER_PROGRAM_WORD_COUNT; i += FLASH_QUADWORD_WORD_COUNT)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD,
                              APP_HEADER_ADDR + (i * sizeof(uint32_t)),
                              (uint32_t)(uintptr_t)&program_words[i]) != HAL_OK)
        {
            break;
        }
    }
}

/* -------------------------------------------------------------------------
 * OTA Flash Functions
 * ------------------------------------------------------------------------- */
HAL_StatusTypeDef OTA_Erase_Bank2(const uint32_t file_size)
{
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    // Using your existing FLASH_PAGE_SIZE macro from flash_layout.h
    const uint32_t pages_to_erase = (file_size + FLASH_PAGE_SIZE - 1) / FLASH_PAGE_SIZE;
    uint32_t page_error = 0;

    FLASH_EraseInitTypeDef EraseInitStruct = {0};
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Banks     = FLASH_BANK_2;
    EraseInitStruct.Page      = 0; // Bank 2 starts at Page 0 internally
    EraseInitStruct.NbPages   = pages_to_erase;

    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&EraseInitStruct, &page_error);
    
    HAL_FLASH_Lock();
    return status;
}

HAL_StatusTypeDef OTA_Write_Chunk(const uint32_t offset, uint8_t *data, const uint16_t length)
{
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    const uint32_t write_addr = OTA_BANK_START_ADDR + offset;
    HAL_StatusTypeDef status = HAL_OK;
    uint16_t bytes_written = 0;

    alignas(16) uint32_t burst_buffer[32];

    // 1. FAST BURST WRITE (128 Bytes at a time)
    while ((length - bytes_written) >= 128)
    {
        // Copy the unaligned SPI payload data into our perfectly aligned buffer
        memcpy(burst_buffer, data + bytes_written, 128);

        // Safely pass the aligned buffer to the Flash Controller
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_BURST, 
                                   write_addr + bytes_written, 
                                   (uint32_t)burst_buffer);

        if (status != HAL_OK) {
            HAL_FLASH_Lock();
            return status;
        }
        bytes_written += 128;
    }

    // 2. LEFTOVER QUAD-WORD WRITE (16 Bytes at a time)
    const uint16_t remaining_bytes = length - bytes_written;
    if (remaining_bytes > 0)
    {
        const uint16_t padded_length = (remaining_bytes + 15) & ~15;
        
        alignas(16) uint8_t quad_word[16];

        for (uint16_t i = 0; i < padded_length; i += 16)
        {
            memset(quad_word, 0xFF, 16);
            const uint16_t bytes_to_copy = ((remaining_bytes - i) < 16) ? (remaining_bytes - i) : 16;
            memcpy(quad_word, data + bytes_written + i, bytes_to_copy);

            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, 
                                       write_addr + bytes_written + i, 
                                       (uint32_t)quad_word);
            if (status != HAL_OK) break;
        }
    }

    HAL_FLASH_Lock();
    return status;
}