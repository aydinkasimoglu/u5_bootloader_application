# U5 Application

The main application firmware for the NUCLEO-U575ZI-Q board. It runs at `0x0800A000` (above the bootloader and its header) and supports being updated remotely over SPI via a companion RP2040 (Pico), which delivers a new image into the OTA slot in Bank 2 for the bootloader to install.

## What it does

The application is a normal firmware image with one extra job: staging its own OTA updates. Pressing the OTA button (debounced, EXTI-driven) kicks off `app_ota_request()`, which drives `app_ota_tick()` in the main loop through a small state machine that:
- talks to the RP2040 over SPI3 using a compact, variable-length frame protocol (`frame.h`, `spi_master.c/h`)
- requests metadata and then pulls the new image down in 2 KB chunks (`CMD_GET_META` / `CMD_REQ_CHUNK`)
- writes each chunk into the OTA slot in flash Bank 2
- once the transfer completes, writes an OTA header with the pending-update flag, size, CRC32, and version, then resets so the bootloader picks it up

`flash_layout.h` defines the shared memory map (bootloader, header, active app, OTA slot) and must stay in sync with the bootloader project's copy. `flash_operations.c/h` wraps the STM32 HAL flash calls used to erase/program the OTA region. `app_header.h` defines the same header struct the bootloader reads to validate and version the app.

## SPI transport

Communication with the RP2040 is a full-duplex, blocking master transaction (`spi_master_transact()`):
1. Wait for the slave's READY pin to go high.
2. Send a request frame (`sync | opcode | length | payload | crc16`).
3. Clock out/in exactly `WIRE_SIZE(payload_len)` bytes via `HAL_SPI_TransmitReceive`.
4. Deassert CS and validate/parse the response frame.

SPI3 is used on PC10/PC11/PC12, with manual chip-select on PD14 and the slave's READY input on PF14.

## Building

Uses CMake with the STMicroelectronics STArm-Clang toolchain (`cmake/starm-clang.cmake`).

```sh
cmake --preset Debug
cmake --build build/Debug
```

There's also a `Release` preset. The post-build step produces:
- `u5_application.hex` / `u5_application.bin` — full image including the header section, for flashing directly at `0x08008000`
- `u5_application_payload.bin` — the app code alone (header section stripped), used to compute size/CRC32 via `Scripts/crc32_calculator.py`
- `ota_image.bin` — a copy of the payload, in the format the bootloader's SPI OTA path expects the RP2040 to serve

## Target Hardware

- MCU: STM32U575xx (Cortex-M33)
- Board: NUCLEO-U575ZI-Q
- Flash: 2 MB, dual-bank
- OTA link: SPI3 to a companion RP2040 (Pico), plus manual CS and a READY handshake line
