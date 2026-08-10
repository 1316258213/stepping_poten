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
#include "stm32f1xx_hal.h"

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
#define VF_B_Pin GPIO_PIN_13
#define VF_B_GPIO_Port GPIOC
#define VF_A_Pin GPIO_PIN_14
#define VF_A_GPIO_Port GPIOC
#define VF_D_Pin GPIO_PIN_15
#define VF_D_GPIO_Port GPIOC
#define RS485_CS_Pin GPIO_PIN_1
#define RS485_CS_GPIO_Port GPIOA
#define SPI1_NSS_Pin GPIO_PIN_4
#define SPI1_NSS_GPIO_Port GPIOC
#define MS41949_RS_Pin GPIO_PIN_0
#define MS41949_RS_GPIO_Port GPIOB
#define LED_IO_Pin GPIO_PIN_12
#define LED_IO_GPIO_Port GPIOA
#define FOCUS_PI_LOW_Pin GPIO_PIN_1
#define FOCUS_PI_LOW_GPIO_Port GPIOC
#define FOCUS_PI_HIGH_Pin GPIO_PIN_1
#define FOCUS_PI_HIGH_GPIO_Port GPIOB
#define IRIS_PI_HIGH_Pin GPIO_PIN_12
#define IRIS_PI_HIGH_GPIO_Port GPIOB
#define IRIS_PI_LOW_Pin GPIO_PIN_13
#define IRIS_PI_LOW_GPIO_Port GPIOB
#define ZOOM_PI_LOW_Pin GPIO_PIN_14
#define ZOOM_PI_LOW_GPIO_Port GPIOB
#define ZOOM_PI_HIGH_Pin GPIO_PIN_15
#define ZOOM_PI_HIGH_GPIO_Port GPIOB

    /* USER CODE BEGIN Private defines */

    /* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
