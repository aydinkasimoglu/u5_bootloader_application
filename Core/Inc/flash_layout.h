/**
 * @file    flash_layout.h
 * @brief   Memory map, flash partitioning, and physical boundaries definitions.
 * 
 * @details This header defines the physical layout of the firmware components 
 *          within the STM32 internal memory. It establishes the strict 
 *          boundaries between the Bootloader, the Application Header, the 
 *          Active Application (Bank 1), and the OTA Download Area (Bank 2).
 *          It also defines physical RAM boundaries used for strict stack 
 *          pointer validation.
 * 
 * @note    Designed for STM32U5 series microcontrollers with 2MB Dual-Bank Flash.
 */

#ifndef FLASH_LAYOUT_H
#define FLASH_LAYOUT_H

/* Flash Memory Boundaries */
#define FLASH_BASE_ADDR         (0x08000000U)  /* Start of Internal Flash */
#define FLASH_END_ADDR          (0x081FFFFFU)  /* End of 2MB Internal Flash */

/* SRAM Boundaries (Used for Stack Pointer Validation) */
#define SRAM_CONTIGUOUS_BASE    (0x20000000U)  /* Start of SRAM1 */
#define SRAM_CONTIGUOUS_END     (0x200C0000U)  /* End of SRAM3 + 1 (768 KB total) */

#define SRAM4_BASE_ADDR         (0x28000000U)  /* Start of SRAM4 (Isolated 16 KB block) */
#define SRAM4_END_ADDR          (0x28004000U)  /* End of SRAM4 + 1 (16 KB total) */

/** 
 * @brief Start address of the Bootloader.
 * @note  Occupies the first 32 KB of Bank 1. 
 */
#define BL_START_ADDR           (0x08000000U)

/** 
 * @brief Start address of the Application Header.
 * @note  Occupies an 8 KB sector immediately following the Bootloader.
 */
#define APP_HEADER_ADDR         (0x08008000U)  /* 32 KB offset from start */

/** 
 * @brief Start address of the Active Application firmware.
 * @note  Offset by 40 KB (32KB Bootloader + 8KB Header) from start.
 */
#define APP_START_ADDR          (0x0800A000U)  /* 40 KB offset from start */

/** 
 * @brief Start address of the OTA Download Slot.
 * @note  Mapped perfectly to the start of Flash Bank 2 for Read-While-Write operations.
 */
#define OTA_BANK_START_ADDR     (0x08100000U)  /* 1 MB offset (Bank 2 Start) */

#define OTA_HEADER_ADDR         (OTA_BANK_START_ADDR)

#define OTA_HEADER_SIZE         (0x00002000U)  /* One 8 KB flash page */

#define OTA_IMAGE_START_ADDR    (OTA_BANK_START_ADDR + OTA_HEADER_SIZE)

/** 
 * @brief Maximum permitted size of the application firmware.
 * @note  Total Bank 1 size (1 MB) minus reserved Bootloader/Header space (40 KB).
 *        1024 KB - 40 KB = 984 KB (0xF6000 bytes).
 *        Constrained to ensure it fits entirely within Bank 1 without spilling over.
 */
#define APP_MAX_SIZE            (0x000F6000U)

#endif /* FLASH_LAYOUT_H */
