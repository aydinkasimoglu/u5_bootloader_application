#include "flash_operations.h"

#include <stdalign.h>

#include "flash_layout.h"

#define FLASH_ERASE_NO_ERROR        (0xFFFFFFFFU)
#define FLASH_QUADWORD_BYTES        (16U)
#define FLASH_BURST_BYTES           (128U)
#define FLASH_QUADWORD_WORD_COUNT   (4U)
#define FLASH_BURST_WORD_COUNT      (32U)

static void Flash_FillBytes(uint8_t *const dst, const uint8_t value, const uint32_t count)
{
    for (uint32_t i = 0U; i < count; ++i)
    {
        dst[i] = value;
    }
}

static void Flash_CopyBytes(uint8_t *const dst, const uint8_t *const src, const uint32_t count)
{
    for (uint32_t i = 0U; i < count; ++i)
    {
        dst[i] = src[i];
    }
}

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

static HAL_StatusTypeDef Flash_ErasePages(uint32_t address, uint32_t count)
{
    if (count == 0U)
    {
        return HAL_ERROR;
    }

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks     = Flash_GetBank(address);
    erase.Page      = Flash_GetPage(address);
    erase.NbPages   = count;

    uint32_t page_error = FLASH_ERASE_NO_ERROR;
    const HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &page_error);
    if (status != HAL_OK)
    {
        return status;
    }

    return (page_error == FLASH_ERASE_NO_ERROR) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef Flash_ProgramHeaderAt(uint32_t address, const app_header_t *header)
{
    if (header == NULL)
    {
        return HAL_ERROR;
    }

    alignas(16) uint8_t quad_word[FLASH_QUADWORD_BYTES];
    const uint8_t *src = (const uint8_t *)header;

    for (uint32_t offset = 0U; offset < sizeof(*header); offset += FLASH_QUADWORD_BYTES)
    {
        const uint32_t remaining = (uint32_t)sizeof(*header) - offset;
        const uint32_t bytes_to_copy = (remaining < FLASH_QUADWORD_BYTES) ? remaining : FLASH_QUADWORD_BYTES;

        Flash_FillBytes(quad_word, 0xFFU, sizeof(quad_word));
        Flash_CopyBytes(quad_word, src + offset, bytes_to_copy);

        const HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD,
                                                           address + offset,
                                                           (uint32_t)(uintptr_t)quad_word);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    return HAL_OK;
}

HAL_StatusTypeDef OTA_Write_Header(const app_header_t *header)
{
    HAL_StatusTypeDef status = HAL_FLASH_Unlock();
    if (status != HAL_OK)
    {
        return status;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    status = Flash_ErasePages(OTA_HEADER_ADDR, 1U);
    if (status == HAL_OK)
    {
        status = Flash_ProgramHeaderAt(OTA_HEADER_ADDR, header);
    }

    (void)HAL_FLASH_Lock();
    return status;
}

/* -------------------------------------------------------------------------
 * OTA Flash Functions
 * ------------------------------------------------------------------------- */
HAL_StatusTypeDef OTA_Erase_Bank2(const uint32_t file_size)
{
    if (file_size == 0U || file_size > APP_MAX_SIZE)
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = HAL_FLASH_Unlock();
    if (status != HAL_OK)
    {
        return status;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    const uint32_t image_pages = (file_size + FLASH_PAGE_SIZE - 1U) / FLASH_PAGE_SIZE;
    status = Flash_ErasePages(OTA_HEADER_ADDR, image_pages + 1U);

    (void)HAL_FLASH_Lock();
    return status;
}

HAL_StatusTypeDef OTA_Write_Chunk(const uint32_t offset, const uint8_t *data, const uint16_t length)
{
    if ((data == NULL) || (length == 0U) || (offset > APP_MAX_SIZE) || (length > (APP_MAX_SIZE - offset)))
    {
        return HAL_ERROR;
    }

    if ((offset & (FLASH_QUADWORD_BYTES - 1U)) != 0U)
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = HAL_FLASH_Unlock();
    if (status != HAL_OK)
    {
        return status;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    const uint32_t write_addr = OTA_IMAGE_START_ADDR + offset;
    uint16_t bytes_written = 0;

    alignas(16) uint32_t burst_buffer[FLASH_BURST_WORD_COUNT];

    while ((length - bytes_written) >= FLASH_BURST_BYTES)
    {
        Flash_CopyBytes((uint8_t *)burst_buffer, data + bytes_written, FLASH_BURST_BYTES);

        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_BURST, 
                                   write_addr + bytes_written, 
                                   (uint32_t)(uintptr_t)burst_buffer);

        if (status != HAL_OK) {
            (void)HAL_FLASH_Lock();
            return status;
        }
        bytes_written += FLASH_BURST_BYTES;
    }

    const uint16_t remaining_bytes = length - bytes_written;
    if (remaining_bytes > 0)
    {
        const uint16_t padded_length = (remaining_bytes + (FLASH_QUADWORD_BYTES - 1U)) &
                                       ~(FLASH_QUADWORD_BYTES - 1U);
        
        alignas(16) uint8_t quad_word[FLASH_QUADWORD_BYTES];

        for (uint16_t i = 0; i < padded_length; i += FLASH_QUADWORD_BYTES)
        {
            const uint16_t remaining = remaining_bytes - i;
            const uint16_t bytes_to_copy = (remaining < FLASH_QUADWORD_BYTES) ? remaining : FLASH_QUADWORD_BYTES;

            Flash_FillBytes(quad_word, 0xFFU, sizeof(quad_word));
            Flash_CopyBytes(quad_word, data + bytes_written + i, bytes_to_copy);

            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, 
                                       write_addr + bytes_written + i, 
                                       (uint32_t)(uintptr_t)quad_word);
            if (status != HAL_OK) break;
        }
    }

    (void)HAL_FLASH_Lock();
    return status;
}
