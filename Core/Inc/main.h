/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32u5xx_hal.h"
#include "stm32u5xx_nucleo.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern CRC_HandleTypeDef hcrc;
extern SPI_HandleTypeDef hspi1;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
#define CS_LOW()   (SPI_CS_GPIO_Port->BSRR = ((uint32_t)SPI_CS_Pin << 16U))
#define CS_HIGH()  (SPI_CS_GPIO_Port->BSRR = SPI_CS_Pin)
#define PICO_READY_IS_HIGH() ((PICO_READY_GPIO_Port->IDR & PICO_READY_Pin) != 0U)
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
#if defined(DEBUG) && (DEBUG > 0)
    // If debugging is on, route the macro to the real function
    void _debug_print(const char *fmt, ...);
    #define debug_print(...) _debug_print(__VA_ARGS__)
#else
    // If debugging is off, completely erase the line from the code
    #define debug_print(...) do { } while (0)
#endif
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define OTA_BUTTON_Pin GPIO_PIN_12
#define OTA_BUTTON_GPIO_Port GPIOF
#define OTA_BUTTON_EXTI_IRQn EXTI12_IRQn
#define PICO_READY_Pin GPIO_PIN_14
#define PICO_READY_GPIO_Port GPIOF
#define SPI_CS_Pin GPIO_PIN_14
#define SPI_CS_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */
#define SPI_TIMEOUT 100
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
