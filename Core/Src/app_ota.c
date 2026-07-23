#include "app_ota.h"

#include <stdbool.h>
#include <stdint.h>

#include "app_header.h"
#include "flash_layout.h"
#include "flash_operations.h"
#include "frame.h"
#include "main.h"
#include "spi_master.h"

#define APP_OTA_BUTTON_DEBOUNCE_MS 250U
#define APP_OTA_META_PAYLOAD_SIZE  12U
#define APP_OTA_REQ_PAYLOAD_SIZE   6U

typedef enum AppOtaState
{
    APP_OTA_IDLE = 0,
    APP_OTA_SEND_PING,
    APP_OTA_WAIT_PING,
    APP_OTA_SEND_META,
    APP_OTA_WAIT_META,
    APP_OTA_ERASE_FLASH,
    APP_OTA_SEND_START,
    APP_OTA_WAIT_START,
    APP_OTA_WRITE_FLASH,
    APP_OTA_REQ_CHUNK,
    APP_OTA_WAIT_CHUNK,
    APP_OTA_FINISH
} AppOtaState_t;

extern const app_header_t app_header;

static volatile uint8_t  s_start_requested = 0U;
static volatile uint8_t  s_busy = 0U;
static volatile uint32_t s_last_button_tick = 0U;

static AppOtaState_t s_state = APP_OTA_IDLE;
static SpiResponseView_t s_rsp;

static uint32_t s_total_size = 0U;
static uint32_t s_bytes_written = 0U;
static uint32_t s_new_version = 0U;
static uint32_t s_expected_crc32 = 0U;
static uint16_t s_requested_len = 0U;

void app_ota_request(void)
{
    const uint32_t current_tick = HAL_GetTick();

    if ((s_start_requested != 0U) || (s_busy != 0U))
    {
        return;
    }

    if ((current_tick - s_last_button_tick) < APP_OTA_BUTTON_DEBOUNCE_MS)
    {
        return;
    }

    s_last_button_tick = current_tick;
    s_start_requested = 1U;
}

bool app_ota_is_busy(void)
{
    return (s_start_requested != 0U) || (s_busy != 0U);
}

void app_ota_commit_and_reset(const uint32_t new_size,
                              const uint32_t new_crc,
                              const uint32_t new_version)
{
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

static void ota_abort(void)
{
    s_state = APP_OTA_IDLE;
    s_busy = 0U;
    s_requested_len = 0U;
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0])
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void write_u32_le(uint8_t *p, const uint32_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)((value >> 8) & 0xFFU);
    p[2] = (uint8_t)((value >> 16) & 0xFFU);
    p[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void write_u16_le(uint8_t *p, const uint16_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)(value >> 8);
}

static void configure_crc16_ccitt(void)
{
    hcrc.Instance = CRC;
    hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_DISABLE;
    hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_DISABLE;
    hcrc.Init.GeneratingPolynomial = 4129;
    hcrc.Init.CRCLength = CRC_POLYLENGTH_16B;
    hcrc.Init.InitValue = 0xFFFF;
    hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
    hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
    hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;

    if (HAL_CRC_Init(&hcrc) != HAL_OK)
    {
        Error_Handler();
    }
}

static void configure_crc32_zlib(void)
{
    hcrc.Instance = CRC;
    hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE;
    hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
    hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_BYTE;
    hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_ENABLE;
    hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;

    if (HAL_CRC_Init(&hcrc) != HAL_OK)
    {
        Error_Handler();
    }
}

static uint32_t ota_crc32_flash(const uint32_t address, const uint32_t size)
{
    configure_crc32_zlib();

    uint32_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t *)address, size);
    crc ^= 0xFFFFFFFFU;

    return crc;
}

static uint16_t ota_next_request_len(void)
{
    const uint32_t remaining = s_total_size - s_bytes_written;

    if (remaining > OTA_CHUNK_SIZE)
    {
        return OTA_CHUNK_SIZE;
    }

    return (uint16_t)remaining;
}

static bool ota_response_length_is_valid(const uint16_t rsp_len)
{
    if (rsp_len == 0U)
    {
        debug_print("[MASTER][FAIL] Empty OTA data response\r\n");
        return false;
    }

    if (rsp_len != s_requested_len)
    {
        debug_print("[MASTER][FAIL] Wrong chunk length: got=%u expected=%u\r\n",
                    rsp_len,
                    s_requested_len);
        return false;
    }

    if ((s_bytes_written + rsp_len) > s_total_size)
    {
        debug_print("[MASTER][FAIL] Chunk exceeds image size: offset=%lu len=%u total=%lu\r\n",
                    (unsigned long)s_bytes_written,
                    rsp_len,
                    (unsigned long)s_total_size);
        return false;
    }

    if ((s_bytes_written & (OTA_QUAD_WORD_SIZE - 1U)) != 0U)
    {
        debug_print("[MASTER][FAIL] Unaligned flash offset: %lu\r\n",
                    (unsigned long)s_bytes_written);
        return false;
    }

    const bool is_final_chunk = ((s_bytes_written + rsp_len) == s_total_size);
    if (!is_final_chunk && ((rsp_len & (OTA_QUAD_WORD_SIZE - 1U)) != 0U))
    {
        debug_print("[MASTER][FAIL] Non-final chunk length is not 16-byte aligned: %u\r\n", rsp_len);
        return false;
    }

    return true;
}

static bool ota_receive_expected(__attribute__((unused)) const char *operation, const uint8_t expected_opcode)
{
    const SpiStatus_t status = spi_master_get_result_view(&s_rsp);
    if (status == SPI_BUSY)
    {
        return false;
    }

    if (status != SPI_OK)
    {
        debug_print("[MASTER][FAIL] %s failed: %s\r\n",
                    operation,
                    spi_master_status_str(status));
        ota_abort();
        return false;
    }

    if (s_rsp.opcode == RSP_ERROR)
    {
        debug_print("[MASTER][ERROR] %s slave error: %.*s\r\n",
                    operation,
                    (int)s_rsp.length,
                    (const char *)s_rsp.payload);
        ota_abort();
        return false;
    }

    if (s_rsp.opcode != expected_opcode)
    {
        debug_print("[MASTER][FAIL] Unexpected %s response: 0x%02X\r\n",
                    operation,
                    s_rsp.opcode);
        ota_abort();
        return false;
    }

    return true;
}

static bool ota_accept_metadata(void)
{
    if (s_rsp.length < APP_OTA_META_PAYLOAD_SIZE)
    {
        debug_print("[MASTER][FAIL] META payload too short (%u bytes); expected 12 bytes\r\n", s_rsp.length);
        return false;
    }

    const uint8_t *payload = s_rsp.payload;
    const uint32_t file_size = read_u32_le(&payload[0]);
    const uint32_t version = read_u32_le(&payload[4]);
    const uint32_t expected_crc = read_u32_le(&payload[8]);

    debug_print("[MASTER][META] size=%lu version=0x%08lX expected_crc=0x%08lX\r\n",
                (unsigned long)file_size,
                (unsigned long)version,
                (unsigned long)expected_crc);

    if ((file_size == 0U) || (file_size > APP_MAX_SIZE))
    {
        debug_print("[MASTER][SKIP] OTA file size is invalid: %lu\r\n", (unsigned long)file_size);
        return false;
    }

    if ((expected_crc == 0U) || (expected_crc == 0xFFFFFFFFU))
    {
        debug_print("[MASTER][SKIP] OTA metadata CRC is invalid: 0x%08lX\r\n", (unsigned long)expected_crc);
        return false;
    }

    if (version <= app_header.version)
    {
        debug_print("[MASTER][SKIP] Candidate 0x%08lX not newer than installed 0x%08lX\r\n",
                    (unsigned long)version,
                    (unsigned long)app_header.version);
        return false;
    }

    s_new_version = version;
    s_total_size = file_size;
    s_expected_crc32 = expected_crc;
    s_bytes_written = 0U;
    s_requested_len = 0U;

    debug_print("[MASTER][INFO] Metadata checks passed.\r\n");
    return true;
}

static void ota_request_next_chunk(void)
{
    uint8_t req_payload[APP_OTA_REQ_PAYLOAD_SIZE];

    write_u32_le(&req_payload[0], s_bytes_written);
    s_requested_len = ota_next_request_len();
    write_u16_le(&req_payload[4], s_requested_len);

    debug_print("[MASTER][REQ] offset=%lu len=%u\r\n",
                (unsigned long)s_bytes_written,
                s_requested_len);

    if (spi_master_submit(CMD_REQ_CHUNK, req_payload, sizeof(req_payload)) == SPI_OK)
    {
        s_state = APP_OTA_WAIT_CHUNK;
    }
}

static void ota_write_current_chunk(void)
{
    if (!ota_response_length_is_valid(s_rsp.length))
    {
        ota_abort();
        return;
    }

    const uint32_t write_offset = s_bytes_written;

    if (OTA_Write_Chunk(write_offset, s_rsp.payload, s_rsp.length) != HAL_OK)
    {
        debug_print("[MASTER][FAIL] Flash Write Error at offset %lu\r\n", (unsigned long)write_offset);
        ota_abort();
        return;
    }

    s_bytes_written += s_rsp.length;
    debug_print("[MASTER][FLASH] Progress: %lu / %lu bytes\r\n",
                (unsigned long)s_bytes_written,
                (unsigned long)s_total_size);

    s_state = (s_bytes_written == s_total_size) ? APP_OTA_FINISH : APP_OTA_REQ_CHUNK;
}

static void ota_finish(void)
{
    debug_print("\r\n[MASTER][SUCCESS] OTA Download Complete! %lu bytes written.\r\n",
                (unsigned long)s_bytes_written);
    debug_print("[MASTER] Verifying Bank 2 before updating header...\r\n");

    if (s_bytes_written != s_total_size)
    {
        debug_print("[MASTER][FAIL] Size mismatch at finish: written=%lu total=%lu\r\n",
                    (unsigned long)s_bytes_written,
                    (unsigned long)s_total_size);
        configure_crc16_ccitt();
        ota_abort();
        return;
    }

    const uint32_t calc_crc = ota_crc32_flash(OTA_IMAGE_START_ADDR, s_total_size);

    debug_print("[MASTER][CRC] calculated=0x%08lX expected=0x%08lX\r\n",
                (unsigned long)calc_crc,
                (unsigned long)s_expected_crc32);

    if (calc_crc != s_expected_crc32)
    {
        debug_print("[MASTER][FAIL] OTA image CRC mismatch. Header will NOT be updated.\r\n");
        configure_crc16_ccitt();
        ota_abort();
        return;
    }

    debug_print("[MASTER][SUCCESS] OTA image verified. Updating header and rebooting...\r\n");
    HAL_Delay(100U);

    app_ota_commit_and_reset(s_total_size, s_expected_crc32, s_new_version);
}

void app_ota_tick(void)
{
    switch (s_state)
    {
        case APP_OTA_IDLE:
            if (s_start_requested != 0U)
            {
                s_start_requested = 0U;
                s_busy = 1U;
                s_state = APP_OTA_SEND_PING;
            }
            break;

        case APP_OTA_SEND_PING:
            if (spi_master_submit(CMD_PING, NULL, 0U) == SPI_OK)
            {
                debug_print("[MASTER] Sending PING\r\n");
                s_state = APP_OTA_WAIT_PING;
            }
            break;

        case APP_OTA_WAIT_PING:
            if (ota_receive_expected("PING", RSP_ACK))
            {
                debug_print("[MASTER][SUCCESS] PING -> RSP_ACK\r\n");
                s_state = APP_OTA_SEND_META;
            }
            break;

        case APP_OTA_SEND_META:
            if (spi_master_submit(CMD_GET_META, NULL, 0U) == SPI_OK)
            {
                debug_print("[MASTER] Sending GET_META\r\n");
                s_state = APP_OTA_WAIT_META;
            }
            break;

        case APP_OTA_WAIT_META:
            if (ota_receive_expected("GET_META", RSP_META))
            {
                debug_print("[MASTER][SUCCESS] META received (%u bytes)\r\n", s_rsp.length);
                if (ota_accept_metadata())
                {
                    s_state = APP_OTA_ERASE_FLASH;
                }
                else
                {
                    ota_abort();
                }
            }
            break;

        case APP_OTA_ERASE_FLASH:
            if (OTA_Erase_Bank2(s_total_size) == HAL_OK)
            {
                debug_print("[MASTER][SUCCESS] Bank 2 Erased.\r\n");
                s_state = APP_OTA_SEND_START;
            }
            else
            {
                debug_print("[MASTER][FAIL] Flash Erase Error!\r\n");
                ota_abort();
            }
            break;

        case APP_OTA_SEND_START:
            s_requested_len = ota_next_request_len();
            if (spi_master_submit(CMD_START_OTA, NULL, 0U) == SPI_OK)
            {
                debug_print("[MASTER] Sending START_OTA; expecting %u bytes\r\n", s_requested_len);
                s_state = APP_OTA_WAIT_START;
            }
            break;

        case APP_OTA_WAIT_START:
            if (ota_receive_expected("START_OTA", RSP_DATA))
            {
                debug_print("[MASTER][SUCCESS] Chunk 0 received (%u bytes)\r\n", s_rsp.length);
                s_state = ota_response_length_is_valid(s_rsp.length) ? APP_OTA_WRITE_FLASH : APP_OTA_IDLE;
                if (s_state == APP_OTA_IDLE)
                {
                    ota_abort();
                }
            }
            break;

        case APP_OTA_WRITE_FLASH:
            ota_write_current_chunk();
            break;

        case APP_OTA_REQ_CHUNK:
            ota_request_next_chunk();
            break;

        case APP_OTA_WAIT_CHUNK:
            if (ota_receive_expected("REQ_CHUNK", RSP_DATA))
            {
                debug_print("[MASTER][RX] chunk offset=%lu got=%u expected=%u\r\n",
                            (unsigned long)s_bytes_written,
                            s_rsp.length,
                            s_requested_len);

                s_state = ota_response_length_is_valid(s_rsp.length) ? APP_OTA_WRITE_FLASH : APP_OTA_IDLE;
                if (s_state == APP_OTA_IDLE)
                {
                    ota_abort();
                }
            }
            break;

        case APP_OTA_FINISH:
            ota_finish();
            break;
    }
}