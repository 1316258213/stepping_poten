/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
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
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

// DMA批量采集优化
#define ADC_SAMPLE_NUM 10
#define ADC_CH_NUM 2
#define ADC_DMA_BUF_LEN (ADC_SAMPLE_NUM * ADC_CH_NUM)

// ADC通道映射：对应 Average_AD_value(ch) 的 ch 参数
#define FOCUS_AD 0
#define ZOOM_AD  1

extern uint16_t ADCData[ADC_SAMPLE_NUM][ADC_CH_NUM];
extern volatile uint8_t adc_data_ready;
int16_t Average_AD_value(uint8_t ch);

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_ADC1_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */

