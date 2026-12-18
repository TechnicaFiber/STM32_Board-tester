/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : uart.h
  * @brief          : Header for uart.c file.
  *                   This file contains all the function prototypes for
  *                   the uart.c file.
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
#ifndef __UART_H__
#define __UART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Exported defines ----------------------------------------------------------*/
#define START_BYTE       0xAA
#define END_BYTE         0x55
#define ESCAPE_BYTE      0x7D
#define ESCAPE_AA        0x01
#define ESCAPE_55        0x02
#define ESCAPE_7D        0x03

#define ACK              0x00
#define NAK              0xFF

// Command definitions
#define CMD_UART_LOOPBACK        0x30
#define CMD_CAN_TEST             0x40
#define CMD_GPIO_READ            0x50  // STM GPIO Read
#define CMD_GPIO_WRITE           0x51  // STM GPIO Write
#define CMD_GPIO_TEST_PIN        0x54
#define CMD_GPIO_TOGGLE          0x55
#define CMD_ADC_READ             0x60  // ADC Read (0x60 per specification)
#define CMD_ADC_READ_RAW         0x10  // ADC Read (Legacy raw format)
#define CMD_DAC_WRITE            0x20  // DAC Write
#define CMD_UART_TEST            0x80

/* Exported types ------------------------------------------------------------*/
typedef enum {
    State_WaitingForStart,
    State_Receiving,
    State_EscapeNext
} ParserState_t;

typedef struct {
    UART_HandleTypeDef *huart;
    ParserState_t state;
    uint8_t buffer[256];
    uint16_t buffer_index;
    uint8_t checksum;
    char line_buf[128];
    uint8_t line_idx;
    uint32_t last_rx_tick;
} UartRxCtx_t;

/* Exported variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart6;

extern char uart_buf[100];
extern UART_HandleTypeDef *g_active_uart;

extern UartRxCtx_t ctx_uart6;
extern UartRxCtx_t ctx_uart7;

/* Exported functions prototypes ---------------------------------------------*/
void MX_UART7_Init(void);
void MX_USART6_UART_Init(void);

uint8_t Calc_CRC8(const uint8_t *data, uint16_t len);
uint8_t Calc_CRC8_Dallas(const uint8_t *data, uint16_t len);
UART_HandleTypeDef* GetUartHandle(uint8_t uart);
HAL_StatusTypeDef USART_SendFramedBuffer(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t length);
void ProcessCommand(uint8_t* data, uint16_t length, uint8_t* response, uint16_t* responseLength);
void ProcessAsciiCommand(char* input_str);
void ResetParser(UartRxCtx_t *ctx);
void FlushRxLineCtx(UartRxCtx_t *ctx);
void ProcessRxByteCtx(UartRxCtx_t *ctx, uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif /* __UART_H__ */
