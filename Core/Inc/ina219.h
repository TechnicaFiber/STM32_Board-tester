/**
  ******************************************************************************
  * @file           : ina219.h
  * @brief          : Header for INA219 I2C voltage sensor driver.
  *                   Supports dual-channel voltage monitoring (12V & 5V rails).
  ******************************************************************************
  */

#ifndef __INA219_H__
#define __INA219_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* INA219 7-bit I2C Addresses (shifted 1 bit left for STM32 HAL) -------------*/
#define INA219_ADDR_12V         (0x40 << 1) // 12V Rail: Default address 0x40 (0x80 for HAL)
#define INA219_ADDR_5V          (0x41 << 1) // 5V Rail:  A0 bridged address 0x41 (0x82 for HAL)

/* INA219 Internal Registers -------------------------------------------------*/
#define INA219_REG_CONFIG       0x00        // Configuration Register
#define INA219_REG_SHUNTVOLTAGE 0x01        // Shunt Voltage Register
#define INA219_REG_BUSVOLTAGE   0x02        // Bus Voltage Register (VOLTAGE ONLY)
#define INA219_REG_POWER        0x03        // Power Register
#define INA219_REG_CURRENT      0x04        // Current Register
#define INA219_REG_CALIBRATION  0x05        // Calibration Register

/* Configuration Defaults ----------------------------------------------------*/
/* 0x399F: 32V Bus Range, Gain /8 (320mV), 12-bit ADC (532us), Continuous Mode */
#define INA219_CONFIG_DEFAULT   0x399F

/* Voltage Channels ----------------------------------------------------------*/
#define INA219_CH_12V           0x01        // Channel 1: 12V Main Rail
#define INA219_CH_5V            0x02        // Channel 2: 5V Logic Rail

/* Exported Functions Prototypes ---------------------------------------------*/
HAL_StatusTypeDef INA219_Init(uint16_t dev_addr);
HAL_StatusTypeDef INA219_InitAll(void);
HAL_StatusTypeDef INA219_ReadBusVoltage(uint16_t dev_addr, uint16_t *voltage_mV);
void BuildVoltageResponse8Byte(uint8_t channel, uint8_t frame[8]);

/* I2C Test & Simulation Utilities -------------------------------------------*/
void I2C_ScanBus(UART_HandleTypeDef *huart);
void I2C_DiagnosePins(UART_HandleTypeDef *huart);
void INA219_SetSimMode(uint8_t enable);
uint8_t INA219_GetSimMode(void);

#ifdef __cplusplus
}
#endif

#endif /* __INA219_H__ */
