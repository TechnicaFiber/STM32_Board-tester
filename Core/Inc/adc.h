/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : adc.h
  * @brief          : Header for adc.c file.
  *                   This file contains all the function prototypes for
  *                   the adc.c file.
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

/* Exported constants --------------------------------------------------------*/
#define ADC_VREF         3.3f    // STM32 VREF+ = 3.3V
#define ADC_RESOLUTION   4095.0f // 12-bit ADC
#define CALIB_FACTOR     5.0f     // Calibration factor = (30K + 7.5K) / 7.5K = 5.0

// Separate calibration factors per channel
#define CALIB_12V        4.611f   // = 5.0 × (12.8 / 13.88)
#define CALIB_5V         4.489f   // = 5.0 × (5.0  /  5.57)

#define OFFSET_12V       0.0f
#define OFFSET_5V        0.0f

/* Exported variables --------------------------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;

extern uint32_t adc1_raw;   // 12V channel raw ADC value
extern uint32_t adc2_raw;   // 5V  channel raw ADC value

extern float voltage_12v;  // Actual measured 12V bus
extern float voltage_5v;   // Actual measured 5V  bus

/* Exported functions prototypes ---------------------------------------------*/
void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
uint32_t ADC_Read(ADC_HandleTypeDef *hadc);
void BuildAdcResponse8Byte(uint8_t channel, uint8_t frame[8]);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
