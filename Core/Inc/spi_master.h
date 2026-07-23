/**
 * @file spi_master.h
 * @brief STM32 SPI master transport layer for the frame protocol.
 *
 * Provides a single blocking call, spi_master_transact(), that:
 *   1. Waits for PICO_READY_Pin to go high (slave has armed DMA and loaded
 *      a valid response frame — safe to start a transaction).
 *   2. Builds a variable-length request frame (header + payload + CRC).
 *   3. Performs a full-duplex HAL_SPI_TransmitReceive for exactly
 *      WIRE_SIZE(tx_payload_len) bytes.
 *   4. Deasserts CS, triggering the slave ISR which immediately pulls
 *      READY low — blocking any further transactions until re-armed.
 *   5. Validates and parses the simultaneously-received response frame.
 *
 * The caller never touches raw buffers, byte offsets, or CRC arithmetic.
 * All protocol details are encapsulated here.
 *
 * Usage:
 *   SpiResponse_t rsp;
 *   SpiStatus_t rc = spi_master_transact(CMD_PING, NULL, 0, &rsp);
 *   if (rc == SPI_OK && rsp.opcode == RSP_ACK) { ... }
 */

#ifndef SPI_MASTER_H
#define SPI_MASTER_H

#include <stdint.h>
#include <stddef.h>

#include "frame.h"

/* -------------------------------------------------------------------------
 * Return codes
 * ---------------------------------------------------------------------- */

typedef enum SpiStatus
{
    SPI_OK              = 0,  /**< Transaction succeeded; response is valid.   */
    SPI_ERR_HAL,              /**< HAL_SPI_TransmitReceive returned an error.  */
    SPI_ERR_NO_SYNC,          /**< Response sync byte missing or 0x00 (idle).  */
    SPI_ERR_TRUNCATED,        /**< Response length field exceeds clocked bytes. */
    SPI_ERR_CRC,              /**< Response CRC mismatch.                       */
    SPI_ERR_BAD_PARAM,        /**< Caller passed an invalid argument.           */
    SPI_ERR_NOT_READY,        /**< Slave READY pin did not assert within        */
                              /**< READY_TIMEOUT_MS — slave unresponsive.       */
    SPI_BUSY,
} SpiStatus_t;

/* -------------------------------------------------------------------------
 * Parsed response handed back to the caller
 * ---------------------------------------------------------------------- */

typedef struct SpiResponse
{
    uint8_t  opcode;                    /**< RSP_* opcode from the slave.   */
    uint16_t length;                    /**< Payload byte count.            */
    uint8_t  payload[MAX_PAYLOAD_SIZE]; /**< Response payload (if any).     */
} SpiResponse_t;

typedef enum SpiState
{
    SPI_STATE_IDLE = 0,
    SPI_STATE_WAIT_READY_PHASE1,
    SPI_STATE_DMA_PHASE1,
    SPI_STATE_WAIT_BUSY_PHASE1,
    SPI_STATE_WAIT_READY_PHASE2,
    SPI_STATE_DMA_PHASE2,
    SPI_STATE_WAIT_BUSY_PHASE2,
    SPI_STATE_DONE,
    SPI_STATE_ERROR
} SpiState_t;

typedef struct SpiResponseView
{
    uint8_t opcode;
    uint16_t length;
    const uint8_t *payload;
} SpiResponseView_t;

/* -------------------------------------------------------------------------
 * Public API
 * ---------------------------------------------------------------------- */

/**
 * @brief Return a human-readable string for an SpiStatus_t value.
 * Useful for printf diagnostics without scattering switch statements.
 */
const char *spi_master_status_str(SpiStatus_t status);

SpiStatus_t spi_master_submit(uint8_t opcode, const uint8_t *tx_payload, uint16_t tx_len);

void spi_master_tick(void);

SpiStatus_t spi_master_get_result(SpiResponse_t *rsp);

SpiStatus_t spi_master_get_result_view(SpiResponseView_t *rsp);

#endif /* SPI_MASTER_H */