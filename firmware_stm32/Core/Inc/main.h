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
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_MCU_Pin GPIO_PIN_13
#define LED_MCU_GPIO_Port GPIOC
#define humidity_sensor1_Pin GPIO_PIN_0
#define humidity_sensor1_GPIO_Port GPIOA
#define humidity_sensor2_Pin GPIO_PIN_1
#define humidity_sensor2_GPIO_Port GPIOA
#define humidity_sensor3_Pin GPIO_PIN_2
#define humidity_sensor3_GPIO_Port GPIOA
#define humidity_sensor4_Pin GPIO_PIN_3
#define humidity_sensor4_GPIO_Port GPIOA
#define PING_ESP32_Pin GPIO_PIN_4
#define PING_ESP32_GPIO_Port GPIOA
#define ESP32_STATUS_Pin GPIO_PIN_5
#define ESP32_STATUS_GPIO_Port GPIOA
#define ESP32_RESET_Pin GPIO_PIN_6
#define ESP32_RESET_GPIO_Port GPIOA
#define EC600N_RESET_Pin GPIO_PIN_8
#define EC600N_RESET_GPIO_Port GPIOA
#define motor_Pin GPIO_PIN_4
#define motor_GPIO_Port GPIOB
#define valve1_Pin GPIO_PIN_5
#define valve1_GPIO_Port GPIOB
#define valve2_Pin GPIO_PIN_8
#define valve2_GPIO_Port GPIOB
#define valve3_Pin GPIO_PIN_9
#define valve3_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
