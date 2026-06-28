/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_header.h"
#include "app_ota.h"
#include "flash_layout.h"
#include "flash_operations.h"
#include "frame.h"
#include "spi_master.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define OTA_BUTTON_DEBOUNCE_MS 250U
#define SPI_TIMEOUT     100
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#if defined(DEBUG) && (DEBUG > 0)
    // If debugging is on, route the macro to the real function
    void _debug_print(const char *fmt, ...);
    #define debug_print(...) _debug_print(__VA_ARGS__)
#else
    // If debugging is off, completely erase the line from the code
    #define debug_print(...) do { } while (0)
#endif
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

CRC_HandleTypeDef hcrc;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef handle_GPDMA1_Channel1;
DMA_HandleTypeDef handle_GPDMA1_Channel0;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
__attribute__((section(".header"))) const app_header_t app_header =
{
  .ota_flag = 0,
  .magic    = 0xABCDEFAB,
  .size     = 37744,
  .crc      = 0x686B3E6A,
  .version  = APP_VERSION(1, 0, 0),
};

volatile uint8_t  start_ota_flag = 0;
volatile uint8_t  spi_handshake_in_progress = 0;
volatile uint32_t last_ota_button_tick = 0U;

uint32_t ota_total_size = 0;
uint32_t ota_bytes_written = 0;
uint32_t ota_new_version = 0;
uint32_t ota_expected_crc32 = 0;
uint16_t ota_requested_len = 0;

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

AppOtaState_t app_ota_state = APP_OTA_IDLE;
SpiResponse_t ota_rsp;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void SystemPower_Config(void);
static void MX_GPIO_Init(void);
static void MX_GPDMA1_Init(void);
static void MX_ICACHE_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CRC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == OTA_BUTTON_Pin)
  {
    const uint32_t current_tick = HAL_GetTick();

    if ((start_ota_flag != 0) || (spi_handshake_in_progress != 0))
    {
      return;
    }

    if ((current_tick - last_ota_button_tick) < OTA_BUTTON_DEBOUNCE_MS)
    {
      return;
    }

    last_ota_button_tick = current_tick;
    start_ota_flag = 1;
  }
}

#if defined(DEBUG) && (DEBUG > 0)
void _debug_print(const char *fmt, ...)
{
  char buf[256];
  va_list args;
  va_start(args, fmt);
  const int len = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (len > 0)
  {
    HAL_UART_Transmit(&huart2, (const uint8_t *)buf, (uint16_t)len, HAL_MAX_DELAY);
  }
}
#endif

static uint32_t read_u32_le(const uint8_t *p)
{
  return ((uint32_t)p[0])
       | ((uint32_t)p[1] << 8)
       | ((uint32_t)p[2] << 16)
       | ((uint32_t)p[3] << 24);
}

static void configure_crc32_zlib(void)
{
  hcrc.Instance                     = CRC;
  hcrc.Init.DefaultPolynomialUse    = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse     = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode  = CRC_INPUTDATA_INVERSION_BYTE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_ENABLE;
  hcrc.InputDataFormat              = CRC_INPUTDATA_FORMAT_BYTES;

  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
}

static uint32_t ota_crc32_padded_flash(uint32_t address, uint32_t size)
{
  const uint32_t padded_size = (size + (OTA_QUAD_WORD_SIZE - 1U)) & ~(OTA_QUAD_WORD_SIZE - 1U);

  configure_crc32_zlib();

  uint32_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t *)address, padded_size);
  crc ^= 0xFFFFFFFFU;

  return crc;
}

static uint16_t ota_next_request_len(void)
{
  const uint32_t remaining = ota_total_size - ota_bytes_written;

  if (remaining > OTA_CHUNK_SIZE)
  {
    return OTA_CHUNK_SIZE;
  }

  return (uint16_t)remaining;
}

static bool ota_response_length_is_valid(uint16_t rsp_len)
{
  if (rsp_len == 0U)
  {
    debug_print("[MASTER][FAIL] Empty OTA data response\r\n");
    return false;
  }

  if (rsp_len != ota_requested_len)
  {
    debug_print("[MASTER][FAIL] Wrong chunk length: got=%u expected=%u\r\n",
                rsp_len, ota_requested_len);
    return false;
  }

  if ((ota_bytes_written + rsp_len) > ota_total_size)
  {
    debug_print("[MASTER][FAIL] Chunk exceeds image size: offset=%lu len=%u total=%lu\r\n",
                (unsigned long)ota_bytes_written,
                rsp_len,
                (unsigned long)ota_total_size);
    return false;
  }

  if ((ota_bytes_written & (OTA_QUAD_WORD_SIZE - 1U)) != 0U)
  {
    debug_print("[MASTER][FAIL] Unaligned flash offset: %lu\r\n",
                (unsigned long)ota_bytes_written);
    return false;
  }

  const bool is_final_chunk = ((ota_bytes_written + rsp_len) == ota_total_size);
  if (!is_final_chunk && ((rsp_len & (OTA_QUAD_WORD_SIZE - 1U)) != 0U))
  {
    debug_print("[MASTER][FAIL] Non-final chunk length is not 16-byte aligned: %u\r\n", rsp_len);
    return false;
  }

  return true;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  SCB->VTOR = APP_START_ADDR;

  __enable_irq();
  /* USER CODE END Init */

  /* Configure the System Power */
  SystemPower_Config();

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_GPDMA1_Init();
  MX_ICACHE_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_BLUE);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  CS_HIGH();

  uint32_t last_led_tick = HAL_GetTick();

  while (1)
  {
    spi_master_tick();

    if ((HAL_GetTick() - last_led_tick) >= 200)
    {
      last_led_tick = HAL_GetTick();
      BSP_LED_Toggle(LED_GREEN);
    }

    switch (app_ota_state)
    {
      case APP_OTA_IDLE:
        if (start_ota_flag == 1)
        {
          start_ota_flag = 0;
          spi_handshake_in_progress = 1;
          app_ota_state = APP_OTA_SEND_PING;
        }
        break;
      case APP_OTA_SEND_PING:
        if (spi_master_submit(CMD_PING, NULL, 0))
        {
          debug_print("[MASTER] Sending PING\r\n");
          app_ota_state = APP_OTA_WAIT_PING;
        }
        break;
      case APP_OTA_WAIT_PING:
      {
        SpiStatus_t status = spi_master_get_result(&ota_rsp);
        if (status == SPI_BUSY) break;

        if (status != SPI_OK)
        {
          debug_print("[MASTER][FAIL] PING failed: %s\r\n", spi_master_status_str(status));
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else if (ota_rsp.opcode == RSP_ERROR)
        { 
          debug_print("[MASTER][ERROR] Slave error: %.*s\r\n", ota_rsp.length, ota_rsp.payload); 
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else if (ota_rsp.opcode != RSP_ACK)
        { 
          debug_print("[MASTER][FAIL] Unexpected PING response: 0x%02X\r\n", ota_rsp.opcode); 
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else
        {
          debug_print("[MASTER][SUCCESS] PING -> RSP_ACK\r\n");
          app_ota_state = APP_OTA_SEND_META; // Move to next step
        }
        break;
      }
      case APP_OTA_SEND_META:
        if (spi_master_submit(CMD_GET_META, NULL, 0) == SPI_OK)
        {
          debug_print("[MASTER] Sending GET_META\r\n");
          app_ota_state = APP_OTA_WAIT_META;
        }
        break;
      case APP_OTA_WAIT_META:
      {
        SpiStatus_t status = spi_master_get_result(&ota_rsp);
        if (status == SPI_BUSY) break; // Still running in background
        
        if (status != SPI_OK)
        { 
          debug_print("[MASTER][FAIL] GET_META failed: %s\r\n", spi_master_status_str(status)); 
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else if (ota_rsp.opcode == RSP_ERROR)
        { 
          debug_print("[MASTER][ERROR] Slave error: %.*s\r\n", ota_rsp.length, ota_rsp.payload); 
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else if (ota_rsp.opcode != RSP_META)
        { 
          debug_print("[MASTER][FAIL] Unexpected GET_META response: 0x%02X\r\n", ota_rsp.opcode); 
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else if (ota_rsp.length < 12U) {
          debug_print("[MASTER][FAIL] META payload too short (%u bytes); expected 12 bytes\r\n", ota_rsp.length);
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
        }
        else {
          debug_print("[MASTER][SUCCESS] META received (%u bytes)\r\n", ota_rsp.length);
          
          const uint8_t *payload = ota_rsp.payload;

          const uint32_t file_size    = read_u32_le(&payload[0]);
          const uint32_t version      = read_u32_le(&payload[4]);
          const uint32_t expected_crc = read_u32_le(&payload[8]);

          debug_print("[MASTER][META] size=%lu version=0x%08lX expected_crc=0x%08lX\r\n",
                      (unsigned long)file_size,
                      (unsigned long)version,
                      (unsigned long)expected_crc);

          if (file_size == 0U || file_size > APP_MAX_SIZE)
          {
            debug_print("[MASTER][SKIP] OTA file size is invalid: %lu\r\n", (unsigned long)file_size);
            app_ota_state = APP_OTA_IDLE;
            spi_handshake_in_progress = 0;
          }
          else if (expected_crc == 0U || expected_crc == 0xFFFFFFFFU)
          {
            debug_print("[MASTER][SKIP] OTA metadata CRC is invalid: 0x%08lX\r\n", (unsigned long)expected_crc);
            app_ota_state = APP_OTA_IDLE;
            spi_handshake_in_progress = 0;
          }
          else if (version <= app_header.version)
          {
            debug_print("[MASTER][SKIP] Candidate 0x%08lX not newer than installed 0x%08lX\r\n",
                   (unsigned long)version, (unsigned long)app_header.version);
            app_ota_state = APP_OTA_IDLE;
            spi_handshake_in_progress = 0;
          }
          else
          {
            ota_new_version = version;
            ota_total_size = file_size;
            ota_expected_crc32 = expected_crc;
            ota_bytes_written = 0U;
            ota_requested_len = 0U;
            
            debug_print("[MASTER][INFO] Metadata checks passed.\r\n");
            app_ota_state = APP_OTA_ERASE_FLASH;
          }
        }
        break;
      }
      case APP_OTA_ERASE_FLASH:
        if (OTA_Erase_Bank2(ota_total_size) == HAL_OK) {
            debug_print("[MASTER][SUCCESS] Bank 2 Erased.\r\n");
            app_ota_state = APP_OTA_SEND_START;
        } else {
            debug_print("[MASTER][FAIL] Flash Erase Error!\r\n");
            app_ota_state = APP_OTA_IDLE; spi_handshake_in_progress = 0;
        }
        break;
      case APP_OTA_SEND_START:
        ota_requested_len = ota_next_request_len();
        if (spi_master_submit(CMD_START_OTA, NULL, 0) == SPI_OK)
        {
          debug_print("[MASTER] Sending START_OTA; expecting %u bytes\r\n", ota_requested_len);
          app_ota_state = APP_OTA_WAIT_START;
        }
        break;
      case APP_OTA_WAIT_START:
      {
        SpiStatus_t status = spi_master_get_result(&ota_rsp);
        if (status == SPI_BUSY) break; 
        
        if (status == SPI_OK && ota_rsp.opcode == RSP_DATA)
        {
          debug_print("[MASTER][SUCCESS] Chunk 0 received (%u bytes)\r\n", ota_rsp.length);

          if (ota_response_length_is_valid(ota_rsp.length))
          {
            app_ota_state = APP_OTA_WRITE_FLASH;
          }
          else
          {
            app_ota_state = APP_OTA_IDLE;
            spi_handshake_in_progress = 0;
          }
        }
        else
        {
          if (status == SPI_OK && ota_rsp.opcode == RSP_ERROR)
          {
            debug_print("[MASTER][ERROR] START_OTA slave error: %.*s\r\n", ota_rsp.length, ota_rsp.payload);
          }
          else
          {
            debug_print("[MASTER][FAIL] START_OTA failed: %s opcode=0x%02X\r\n",
                        spi_master_status_str(status), ota_rsp.opcode);
          }
          app_ota_state = APP_OTA_IDLE; spi_handshake_in_progress = 0;
        }
        break;
      }
      case APP_OTA_WRITE_FLASH:
      {
        if (!ota_response_length_is_valid(ota_rsp.length))
        {
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
          break;
        }

        const uint32_t write_offset = ota_bytes_written;

        if (OTA_Write_Chunk(write_offset, ota_rsp.payload, ota_rsp.length) == HAL_OK) {
            ota_bytes_written += ota_rsp.length;
            debug_print("[MASTER][FLASH] Progress: %lu / %lu bytes\r\n", ota_bytes_written, ota_total_size);
            
            if (ota_bytes_written == ota_total_size) {
                app_ota_state = APP_OTA_FINISH;
            } else {
                app_ota_state = APP_OTA_REQ_CHUNK;
            }
        } else {
            debug_print("[MASTER][FAIL] Flash Write Error at offset %lu\r\n", write_offset);
            app_ota_state = APP_OTA_IDLE; spi_handshake_in_progress = 0;
        }
        break;
      }
      case APP_OTA_REQ_CHUNK:
      {
        // Build the payload: [Offset: 4 bytes] [Length: 2 bytes]
        uint8_t req_payload[6];
        req_payload[0] = (uint8_t)(ota_bytes_written & 0xFF);
        req_payload[1] = (uint8_t)((ota_bytes_written >> 8) & 0xFF);
        req_payload[2] = (uint8_t)((ota_bytes_written >> 16) & 0xFF);
        req_payload[3] = (uint8_t)((ota_bytes_written >> 24) & 0xFF);
        
        ota_requested_len = ota_next_request_len();
        
        req_payload[4] = (uint8_t)(ota_requested_len & 0xFF);
        req_payload[5] = (uint8_t)((ota_requested_len >> 8) & 0xFF);

        debug_print("[MASTER][REQ] offset=%lu len=%u\r\n",
                    (unsigned long)ota_bytes_written,
                    ota_requested_len);

        if (spi_master_submit(CMD_REQ_CHUNK, req_payload, sizeof(req_payload)) == SPI_OK)
        {
          app_ota_state = APP_OTA_WAIT_CHUNK;
        }
        break;
      }
      case APP_OTA_WAIT_CHUNK:
      {
        SpiStatus_t status = spi_master_get_result(&ota_rsp);
        if (status == SPI_BUSY) break; 
        
        if (status == SPI_OK && ota_rsp.opcode == RSP_DATA) {
          debug_print("[MASTER][RX] chunk offset=%lu got=%u expected=%u\r\n",
                      (unsigned long)ota_bytes_written,
                      ota_rsp.length,
                      ota_requested_len);

          if (ota_response_length_is_valid(ota_rsp.length))
          {
            app_ota_state = APP_OTA_WRITE_FLASH;
          }
          else
          {
            app_ota_state = APP_OTA_IDLE;
            spi_handshake_in_progress = 0;
          }
        } else {
          if (status == SPI_OK && ota_rsp.opcode == RSP_ERROR)
          {
            debug_print("[MASTER][ERROR] REQ_CHUNK slave error: %.*s\r\n", ota_rsp.length, ota_rsp.payload);
          }
          else
          {
            debug_print("[MASTER][FAIL] REQ_CHUNK failed: %s opcode=0x%02X\r\n",
                        spi_master_status_str(status), ota_rsp.opcode);
          }
          app_ota_state = APP_OTA_IDLE; spi_handshake_in_progress = 0;
        }
        break;
      }
      case APP_OTA_FINISH:
      {
        debug_print("\r\n[MASTER][SUCCESS] OTA Download Complete! %lu bytes written.\r\n", ota_bytes_written);
        debug_print("[MASTER] Verifying Bank 2 before updating header...\r\n");

        if (ota_bytes_written != ota_total_size)
        {
          debug_print("[MASTER][FAIL] Size mismatch at finish: written=%lu total=%lu\r\n",
                      (unsigned long)ota_bytes_written,
                      (unsigned long)ota_total_size);
          MX_CRC_Init();
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
          break;
        }

        const uint32_t calc_crc = ota_crc32_padded_flash(OTA_BANK_START_ADDR, ota_total_size);

        debug_print("[MASTER][CRC] calculated=0x%08lX expected=0x%08lX\r\n",
                    (unsigned long)calc_crc,
                    (unsigned long)ota_expected_crc32);

        if (calc_crc != ota_expected_crc32)
        {
          debug_print("[MASTER][FAIL] OTA image CRC mismatch. Header will NOT be updated.\r\n");
          MX_CRC_Init(); /* Restore CRC16 configuration used by spi_master.c */
          app_ota_state = APP_OTA_IDLE;
          spi_handshake_in_progress = 0;
          break;
        }

        debug_print("[MASTER][SUCCESS] OTA image verified. Updating header and rebooting...\r\n");
        HAL_Delay(100); // Give UART a tiny moment to flush the print
        
        EnableOTARequest(ota_total_size, ota_expected_crc32, ota_new_version);
        
        break;
      }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_0;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV4;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 1;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLLVCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV8;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Power Configuration
  * @retval None
  */
static void SystemPower_Config(void)
{

  /*
   * Disable the internal Pull-Up in Dead Battery pins of UCPD peripheral
   */
  HAL_PWREx_DisableUCPDDeadBattery();

  /*
   * Switch to SMPS regulator instead of LDO
   */
  if (HAL_PWREx_ConfigSupply(PWR_SMPS_SUPPLY) != HAL_OK)
  {
    Error_Handler();
  }
/* USER CODE BEGIN PWR */
/* USER CODE END PWR */
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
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
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief GPDMA1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPDMA1_Init(void)
{

  /* USER CODE BEGIN GPDMA1_Init 0 */

  /* USER CODE END GPDMA1_Init 0 */

  /* Peripheral clock enable */
  __HAL_RCC_GPDMA1_CLK_ENABLE();

  /* GPDMA1 interrupt Init */
    HAL_NVIC_SetPriority(GPDMA1_Channel0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel0_IRQn);
    HAL_NVIC_SetPriority(GPDMA1_Channel1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);

  /* USER CODE BEGIN GPDMA1_Init 1 */

  /* USER CODE END GPDMA1_Init 1 */
  /* USER CODE BEGIN GPDMA1_Init 2 */

  /* USER CODE END GPDMA1_Init 2 */

}

/**
  * @brief ICACHE Initialization Function
  * @param None
  * @retval None
  */
static void MX_ICACHE_Init(void)
{

  /* USER CODE BEGIN ICACHE_Init 0 */

  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */

  /* USER CODE END ICACHE_Init 1 */

  /** Enable instruction cache in 1-way (direct mapped cache)
  */
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  SPI_AutonomousModeConfTypeDef HAL_SPI_AutonomousMode_Cfg_Struct = {0};

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x7;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  hspi1.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
  hspi1.Init.ReadyPolarity = SPI_RDY_POLARITY_HIGH;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerState = SPI_AUTO_MODE_DISABLE;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerSelection = SPI_GRP1_GPDMA_CH0_TCF_TRG;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerPolarity = SPI_TRIG_POLARITY_RISING;
  if (HAL_SPIEx_SetConfigAutonomousMode(&hspi1, &HAL_SPI_AutonomousMode_Cfg_Struct) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : OTA_BUTTON_Pin */
  GPIO_InitStruct.Pin = OTA_BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(OTA_BUTTON_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PICO_READY_Pin */
  GPIO_InitStruct.Pin = PICO_READY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(PICO_READY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI_CS_Pin */
  GPIO_InitStruct.Pin = SPI_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SPI_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI12_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI12_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM17 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM17)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
    /* Rapidly blink the BLUE led to indicate a HAL_ERROR */
    BSP_LED_Toggle(LED_BLUE);
    for(volatile int i = 0; i < 500000; i++); // Crude delay
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
