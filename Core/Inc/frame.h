/**
 * @file frame.h
 * @brief Shared SPI wire-frame definitions for the STM32-RP2040 OTA protocol.
 *
 * Wire format (variable length, little-endian):
 *   [sync:1][opcode:1][length:2][payload:0..MAX_PAYLOAD_SIZE][crc16:2]
 *
 * The CRC is not a struct member — it is written immediately after the live
 * payload bytes so every frame is compact on the wire. A CMD_PING with no
 * payload is 6 bytes; a full OTA chunk is 134 bytes (4 + 128 + 2).
 *
 * This header is included on both sides of the link. All sizes, opcodes,
 * and response codes must be kept in sync between the STM32 and RP2040
 * builds.
 */

#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>

/* -------------------------------------------------------------------------
 * Wire-format constants
 * ---------------------------------------------------------------------- */
 
#define FRAME_SYNC_BYTE     (0x5AU)
 
/* sync(1) + opcode(1) + length(2) */
#define FRAME_HEADER_SIZE   (4U)
#define FRAME_CRC_SIZE      (2U)

#define OTA_CHUNK_SIZE      (2048U)   /* 128 quad-words */
#define OTA_PAGE_SIZE       (8192U)   /* 8 KB */
#define OTA_QUAD_WORD_SIZE  (16U)     /* minimum write unit (4 x 32-bit) */

#define MAX_PAYLOAD_SIZE    OTA_CHUNK_SIZE   /* frame payload capacity == one OTA chunk     */
 
/* Total bytes on the wire for a given payload length */
#define WIRE_SIZE(payload_len) \
    (FRAME_HEADER_SIZE + (payload_len) + FRAME_CRC_SIZE)
 
/* Largest possible wire frame */
#define FRAME_MAX_WIRE_BYTES    WIRE_SIZE(MAX_PAYLOAD_SIZE)

/* -------------------------------------------------------------------------
 * Command opcodes (master -> slave)
 * ---------------------------------------------------------------------- */
 
#define CMD_PING         (0x10U)
#define CMD_GET_META     (0x11U)
#define CMD_START_OTA    (0x12U)
#define CMD_REQ_CHUNK    (0x13U)
#define CMD_ABORT        (0x14U)
#define CMD_NOP          (0xFFU) /* Dummy read-response frame; slave replies without changing state */
 
/* -------------------------------------------------------------------------
 * Response opcodes (slave -> master)
 * ---------------------------------------------------------------------- */
 
#define RSP_ACK          (0xA0U)
#define RSP_META         (0xA1U)
#define RSP_DATA         (0xA2U)
#define RSP_ERROR        (0xE0U)

/* -------------------------------------------------------------------------
 * Frame struct
 *
 * payload[] is a fixed-size buffer large enough for the largest legal
 * payload. Only frame->length bytes of it carry live data; the rest is
 * unused padding that never reaches the wire.
 *
 * crc16 is intentionally absent: it is placed dynamically by
 * prepare_response_frame() and read dynamically by frame_crc_ptr().
 * ---------------------------------------------------------------------- */
 
typedef struct __attribute__((packed)) SpiFrame
{
    uint8_t  sync;                      /* Always FRAME_SYNC_BYTE           */
    uint8_t  opcode;                    /* CMD_* or RSP_* constant          */
    uint16_t length;                    /* Live payload bytes (0..MAX)       */
    uint8_t  payload[MAX_PAYLOAD_SIZE]; /* Payload buffer; only [0..length) */
} SpiFrame_t;

/** -------------------------------------------------------------------------
 * CRC access helpers
 *
 * The CRC occupies the two bytes immediately after payload[0..length-1]
 * in a raw wire buffer. These helpers encapsulate that arithmetic so it
 * appears in exactly one place.
 *
 * @param buf        Pointer to the start of a raw wire buffer.
 * @param pay_len    Value of frame->length for this frame.
 * ---------------------------------------------------------------------- */
 
static inline uint8_t *frame_crc_ptr(uint8_t *buf, const uint16_t pay_len)
{
    return buf + FRAME_HEADER_SIZE + pay_len;
}
 
static inline const uint8_t *frame_crc_ptr_const(const uint8_t *buf, const uint16_t pay_len)
{
    return buf + FRAME_HEADER_SIZE + pay_len;
}
 
/* Read the CRC from a raw wire buffer (little-endian). */
static inline uint16_t frame_read_crc(const uint8_t *buf, const uint16_t pay_len)
{
    const uint8_t *p = frame_crc_ptr_const(buf, pay_len);
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}
 
/* Write a CRC into a raw wire buffer (little-endian). */
static inline void frame_write_crc(uint8_t *buf, const uint16_t pay_len, const uint16_t crc)
{
    uint8_t *p = frame_crc_ptr(buf, pay_len);
    p[0] = (uint8_t)(crc & 0xFFU);
    p[1] = (uint8_t)(crc >> 8);
}

#endif /* FRAME_H */