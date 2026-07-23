/**
 * @file spi_master.c
 * @brief STM32 SPI master transport layer — implementation.
 *
 * Depends on:
 *   - frame.h      : shared wire-format definitions
 *   - spi_master.h : public API
 *   - main.h       : hspi1, CS_LOW(), CS_HIGH(), PICO_READY_GPIO_Port,
 *                    PICO_READY_Pin, SPI_TIMEOUT (STM32 CubeMX output)
 *
 * Handshake sequence for every transaction:
 *   1. Wait for PICO_READY_Pin to go high (slave has armed DMA and loaded
 *      a response frame).
 *   2. Assert CS low.
 *   3. Transfer exactly WIRE_SIZE(tx_payload_len) bytes full-duplex.
 *   4. Deassert CS high — triggers the slave's rising-edge ISR which
 *      immediately pulls READY low.
 *   5. Parse the received bytes.
 */

#include "spi_master.h"

#include <stdio.h>

#include "main.h"       /* hcrc, hspi1, CS_LOW(), CS_HIGH(), SPI_TIMEOUT */

/* -------------------------------------------------------------------------
 * Configuration
 * ---------------------------------------------------------------------- */
 
/*
 * How long to wait for PICO_READY_Pin before giving up.
 * In normal operation the slave re-arms in well under a millisecond.
 * 100 ms is generous enough to cover cold-start and heavy processing.
 */
#define READY_TIMEOUT_MS    (5000U)

/* -------------------------------------------------------------------------
 * Private: static transfer buffers
 *
 * Kept here rather than on the stack to avoid blowing the STM32 default
 * 512-byte main stack with 262-byte arrays. Static also means the linker
 * places them in .bss (zero-initialised), which is fine for our use.
 *
 * s_nop_tx_buf holds a pre-built CMD_NOP frame used in the phase-2
 * "read response" transfer.  It is built once on first use.
 * ---------------------------------------------------------------------- */

static uint8_t s_tx_buf[FRAME_MAX_WIRE_BYTES];
static uint8_t s_rx_buf[FRAME_MAX_WIRE_BYTES];
static uint8_t s_nop_tx_buf[FRAME_MAX_WIRE_BYTES]; /* zero-filled by BSS; NOP frame written on first call */

static volatile SpiState_t s_spi_state         = SPI_STATE_IDLE;
static volatile uint8_t    s_dma_txrx_complete = 0;
static uint32_t    s_state_timeout    = 0U;
static uint16_t    s_current_wire_len = 0;
static SpiStatus_t s_final_status     = SPI_OK;

static void bytes_copy(uint8_t *const dst, const uint8_t *const src, const uint32_t length)
{
    for (uint32_t i = 0U; i < length; ++i)
    {
        dst[i] = src[i];
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1) {
        s_dma_txrx_complete = 1;
    }
}

/* -------------------------------------------------------------------------
 * Private: CRC-16/CCITT-FALSE
 * Polynomial 0x1021, initial value 0xFFFF
 * ---------------------------------------------------------------------- */

static uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    return (uint16_t)HAL_CRC_Calculate(&hcrc, (uint32_t *)data, (uint32_t)length);
}

/* -------------------------------------------------------------------------
 * Private: build the CMD_NOP frame into s_nop_tx_buf (done once).
 *
 * The rest of s_nop_tx_buf remains 0x00 (from BSS). The slave receives
 * FRAME_MAX_WIRE_BYTES bytes during the phase-2 transfer; the valid
 * CMD_NOP frame sits in the first WIRE_SIZE(0) bytes and the slave
 * tolerates the trailing zeros.
 * ---------------------------------------------------------------------- */

static void build_nop_frame(void)
{
    static uint8_t built = 0;
    if (built) return;

    SpiFrame_t *f = (SpiFrame_t *)s_nop_tx_buf;
    f->sync   = FRAME_SYNC_BYTE;
    f->opcode = CMD_NOP;
    f->length = 0U;
    uint16_t crc = crc16_ccitt(s_nop_tx_buf, FRAME_HEADER_SIZE);
    frame_write_crc(s_nop_tx_buf, 0U, crc);

    built = 1;
}

/* -------------------------------------------------------------------------
 * Private: build a request frame into s_tx_buf
 *
 * Returns the total wire byte count (WIRE_SIZE(payload_len)).
 * ---------------------------------------------------------------------- */

static uint16_t build_request(uint8_t        opcode,
                               const uint8_t *payload,
                               uint16_t       payload_len)
{
    SpiFrame_t *f = (SpiFrame_t *)s_tx_buf;
    f->sync   = FRAME_SYNC_BYTE;
    f->opcode = opcode;
    f->length = payload_len;

    if (payload_len > 0 && payload != NULL) {
        bytes_copy(f->payload, payload, payload_len);
    }

    uint16_t crc = crc16_ccitt(s_tx_buf, FRAME_HEADER_SIZE + payload_len);
    frame_write_crc(s_tx_buf, payload_len, crc);

    return (uint16_t)WIRE_SIZE(payload_len);
}

/* -------------------------------------------------------------------------
 * Private: parse and validate the response in s_rx_buf
 * ---------------------------------------------------------------------- */

static SpiStatus_t parse_response(uint16_t xfer_len)
{
    /* Minimum viable frame: header + zero payload + CRC */
    if (xfer_len < (uint16_t)WIRE_SIZE(0)) {
        return SPI_ERR_TRUNCATED;
    }

    /* Sync byte — 0x00 means the slave was idle / not ready */
    if (s_rx_buf[0] != FRAME_SYNC_BYTE) {
        return SPI_ERR_NO_SYNC;
    }

    /* Length field — little-endian at bytes [2..3] */
    uint16_t pay_len = (uint16_t)s_rx_buf[2] | ((uint16_t)s_rx_buf[3] << 8);

    /* Ensure the full frame fits inside what we actually clocked */
    uint16_t expected = (uint16_t)WIRE_SIZE(pay_len);
    if (expected > xfer_len) {
        return SPI_ERR_TRUNCATED;
    }

    /* CRC check */
    uint16_t calc_crc = crc16_ccitt(s_rx_buf, FRAME_HEADER_SIZE + pay_len);
    uint16_t wire_crc = frame_read_crc(s_rx_buf, pay_len);
    if (calc_crc != wire_crc) {
        return SPI_ERR_CRC;
    }

    return SPI_OK;
}

/* -------------------------------------------------------------------------
 * Public API
 * ---------------------------------------------------------------------- */

SpiStatus_t spi_master_submit(uint8_t opcode, const uint8_t *tx_payload, uint16_t tx_len) {
    if (s_spi_state != SPI_STATE_IDLE && s_spi_state != SPI_STATE_DONE && s_spi_state != SPI_STATE_ERROR) {
        return SPI_BUSY; // Transfer already in progress
    }
    if (tx_len > MAX_PAYLOAD_SIZE) {
        return SPI_ERR_BAD_PARAM;
    }

    build_nop_frame();
    
    s_current_wire_len = build_request(opcode, tx_payload, tx_len);
    s_state_timeout = HAL_GetTick(); // Start timer
    
    // Kick off the state machine
    s_spi_state = SPI_STATE_WAIT_READY_PHASE1;
    return SPI_OK;
}

void spi_master_tick(void) {
    switch (s_spi_state) {
        case SPI_STATE_IDLE:
        case SPI_STATE_DONE:
        case SPI_STATE_ERROR:
            // Nothing to do
            break;

        case SPI_STATE_WAIT_READY_PHASE1:
            if (PICO_READY_IS_HIGH())
            {
                // Pico is ready. Pull CS low and start DMA transmission.
                CS_LOW();
                s_dma_txrx_complete = 0;
                if (HAL_SPI_TransmitReceive_DMA(&hspi1, s_tx_buf, s_rx_buf, s_current_wire_len) != HAL_OK)
                {
                    CS_HIGH();
                    s_final_status = SPI_ERR_HAL;
                    s_spi_state = SPI_STATE_ERROR;
                }
                else
                {
                    s_spi_state = SPI_STATE_DMA_PHASE1;
                }
            }
            else if ((HAL_GetTick() - s_state_timeout) > READY_TIMEOUT_MS)
            {
                s_final_status = SPI_ERR_NOT_READY;
                s_spi_state = SPI_STATE_ERROR;
            }
            break;

        case SPI_STATE_DMA_PHASE1:
            // Waiting for DMA interrupt flag
            if (s_dma_txrx_complete)
            {
                CS_HIGH(); // Crucial: Pull CS high AFTER DMA is totally done
                s_state_timeout = HAL_GetTick(); // Reset timer for Phase 2
                s_spi_state = SPI_STATE_WAIT_BUSY_PHASE1;
            }
            break;
        
        case SPI_STATE_WAIT_BUSY_PHASE1:
            // Wait for Pico to pull READY low in response to CS going high.
            if (HAL_GPIO_ReadPin(PICO_READY_GPIO_Port, PICO_READY_Pin) == GPIO_PIN_RESET)
            {
                s_state_timeout = HAL_GetTick();
                s_spi_state = SPI_STATE_WAIT_READY_PHASE2;
            }
            else if ((HAL_GetTick() - s_state_timeout) > READY_TIMEOUT_MS)
            {
                s_final_status = SPI_ERR_NOT_READY;
                s_spi_state = SPI_STATE_ERROR;
            }
            break;

        case SPI_STATE_WAIT_READY_PHASE2:
            if (HAL_GPIO_ReadPin(PICO_READY_GPIO_Port, PICO_READY_Pin) == GPIO_PIN_SET)
            {
                // Pico loaded response. Pull CS low and start Phase 2 NOP DMA.
                CS_LOW();
                s_dma_txrx_complete = 0;
                if (HAL_SPI_TransmitReceive_DMA(&hspi1, s_nop_tx_buf, s_rx_buf, FRAME_MAX_WIRE_BYTES) != HAL_OK)
                {
                    CS_HIGH();
                    s_final_status = SPI_ERR_HAL;
                    s_spi_state = SPI_STATE_ERROR;
                }
                else
                {
                    s_spi_state = SPI_STATE_DMA_PHASE2;
                }
            }
            else if ((HAL_GetTick() - s_state_timeout) > READY_TIMEOUT_MS)
            {
                s_final_status = SPI_ERR_NOT_READY;
                s_spi_state = SPI_STATE_ERROR;
            }
            break;

        case SPI_STATE_DMA_PHASE2:
            if (s_dma_txrx_complete)
            {
                CS_HIGH(); 
                s_state_timeout = HAL_GetTick();
                s_spi_state = SPI_STATE_WAIT_BUSY_PHASE2;
            }
            break;
        
        case SPI_STATE_WAIT_BUSY_PHASE2:
             // Wait for Pico to pull READY low before declaring the transaction entirely DONE
            if (HAL_GPIO_ReadPin(PICO_READY_GPIO_Port, PICO_READY_Pin) == GPIO_PIN_RESET) {
                s_final_status = parse_response(FRAME_MAX_WIRE_BYTES);
                
                if (s_final_status == SPI_OK) {
                    s_spi_state = SPI_STATE_DONE;
                } else {
                    s_spi_state = SPI_STATE_ERROR;
                }
            } else if ((HAL_GetTick() - s_state_timeout) > READY_TIMEOUT_MS) {
                s_final_status = SPI_ERR_NOT_READY;
                s_spi_state = SPI_STATE_ERROR;
            }
            break;
    }
}

// 3. Get the result (Called by your application to check if data is ready)
SpiStatus_t spi_master_get_result(SpiResponse_t *rsp) {
    if (s_spi_state == SPI_STATE_IDLE) {
        return SPI_OK; // Nothing was happening
    }
    if (s_spi_state == SPI_STATE_DONE) {
        if (rsp != NULL) {
            uint16_t pay_len = (uint16_t)s_rx_buf[2] | ((uint16_t)s_rx_buf[3] << 8);
            rsp->opcode = s_rx_buf[1];
            rsp->length = pay_len;
            if (pay_len > 0U) {
                bytes_copy(rsp->payload, s_rx_buf + FRAME_HEADER_SIZE, pay_len);
            }
        }
        s_spi_state = SPI_STATE_IDLE; // Reset FSM for next transaction
        return SPI_OK;
    }
    if (s_spi_state == SPI_STATE_ERROR) {
        s_spi_state = SPI_STATE_IDLE; // Reset FSM
        return s_final_status;  // Return whatever error caused the crash
    }
    
    // If it's none of the above, it's still running in the background
    return SPI_BUSY; 
}

SpiStatus_t spi_master_get_result_view(SpiResponseView_t *rsp)
{
    if (s_spi_state == SPI_STATE_IDLE) {
        return SPI_OK;
    }

    if (s_spi_state == SPI_STATE_DONE) {
        if (rsp != NULL) {
            const uint16_t pay_len =
                (uint16_t)s_rx_buf[2] | ((uint16_t)s_rx_buf[3] << 8);

            rsp->opcode = s_rx_buf[1];
            rsp->length = pay_len;
            rsp->payload = (pay_len > 0U) ? &s_rx_buf[FRAME_HEADER_SIZE] : NULL;
        }

        s_spi_state = SPI_STATE_IDLE;
        return SPI_OK;
    }

    if (s_spi_state == SPI_STATE_ERROR) {
        s_spi_state = SPI_STATE_IDLE;
        return s_final_status;
    }

    return SPI_BUSY;
}

const char *spi_master_status_str(SpiStatus_t status)
{
    switch (status) {
        case SPI_OK:              return "OK";
        case SPI_ERR_HAL:         return "HAL error";
        case SPI_ERR_NO_SYNC:     return "no sync / slave idle";
        case SPI_ERR_TRUNCATED:   return "response truncated";
        case SPI_ERR_CRC:         return "CRC mismatch";
        case SPI_ERR_BAD_PARAM:   return "bad parameter";
        case SPI_ERR_NOT_READY:   return "slave not ready (timeout)";
        default:                  return "unknown";
    }
}
