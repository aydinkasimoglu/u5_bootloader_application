/**
 * @file    app_header.h
 * @brief   Application firmware header definition.
 * 
 * @details Defines the structure of the application header stored in Flash. 
 *          This header is read by the bootloader to validate the firmware's 
 *          integrity and to determine if an OTA update is pending.
 *          The structure is explicitly padded to 32 bytes to ensure safe 
 *          and aligned 16-byte (Quad-Word) flash programming on STM32U5.
 */

#ifndef APP_HEADER_H
#define APP_HEADER_H

#include <stdint.h>

/** 
 * @defgroup Header_Magic Application Header Magic Number
 * @brief    Used to quickly identify a valid header structure in memory.
 * @{
 */
#define APP_HEADER_MAGIC    (0xABCDEFABU)
/** @} */

/** 
 * @defgroup OTA_Flags OTA Update Request Flags
 * @brief    Explicit states for the OTA process to prevent accidental updates.
 * @{
 */
/* Alternating bit pattern ensures flash corruption doesn't trigger false OTA */
#define OTA_FLAG_PENDING    (0x5AA55AA5U)  
/* Default state of erased flash */
#define OTA_FLAG_IDLE       (0xFFFFFFFFU)  
/** @} */

/** 
 * @defgroup App_Versioning Application Versioning Macros
 * @brief    Macros to encode and decode semantic versions into a single 32-bit word.
 *           Format: [8 bits unused] [8 bits Major] [8 bits Minor] [8 bits Patch]
 * @{
 */
#define APP_VERSION(major, minor, patch) \
    (((uint32_t)(major) << 16) | ((uint32_t)(minor) << 8) | ((uint32_t)(patch)))

#define APP_VERSION_MAJOR(v) (((v) >> 16) & 0xFFU)
#define APP_VERSION_MINOR(v) (((v) >>  8) & 0xFFU)
#define APP_VERSION_PATCH(v) (((v)      ) & 0xFFU)
/** @} */

/**
 * @brief Firmware application header structure.
 */
typedef struct app_header
{
    uint32_t ota_flag;      /* Set to OTA_FLAG_PENDING when a new image is in Bank 2 */
    uint32_t magic;         /* Must match APP_HEADER_MAGIC */
    uint32_t size;          /* Application size in bytes */
    uint32_t crc;           /* CRC32 of the application */
    uint32_t version;       /* Application version */
    uint32_t reserved[3];   /* Explicit padding to reach exactly 32 bytes (2 Quad-Words)*/
} app_header_t;

#endif /* APP_HEADER_H */