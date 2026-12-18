/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : uart.c
  * @brief          : This file provides code for the configuration
  *                   of the UART instances and communication protocol parser.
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
#include "uart.h"
#include "gpio.h"
#include "adc.h"
#include "ina219.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

UART_HandleTypeDef huart7;
UART_HandleTypeDef huart6;

char uart_buf[100];         // UART print buffer

UART_HandleTypeDef *g_active_uart = &huart6;

UartRxCtx_t ctx_uart6 = { .huart = &huart6, .state = State_WaitingForStart, .buffer_index = 0, .checksum = 0, .line_idx = 0, .last_rx_tick = 0 };
UartRxCtx_t ctx_uart7 = { .huart = &huart7, .state = State_WaitingForStart, .buffer_index = 0, .checksum = 0, .line_idx = 0, .last_rx_tick = 0 };

// Standard CRC-8 (Polynomial: 0x07 = x^8 + x^2 + x + 1)
uint8_t Calc_CRC8(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0x00;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
    }
    return crc;
}

// Dallas / Maxim CRC-8 (Polynomial: 0x31)
uint8_t Calc_CRC8_Dallas(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0x00;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x31;
            else
                crc <<= 1;
        }
    }
    return crc;
}

UART_HandleTypeDef* GetUartHandle(uint8_t uart) {
    switch (uart) {
        case 1: return &huart6; // Primary test / PC UART (USART6)
        case 2: return &huart6;
        case 3: return &huart7; // Secondary UART / LPC UART (UART7)
        case 6: return &huart6;
        case 7: return &huart7;
        default: return g_active_uart;
    }
}

HAL_StatusTypeDef USART_SendFramedBuffer(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t length) {
    if (uart == NULL || data == NULL || length == 0) return HAL_ERROR;
    uint8_t frame[256];
    uint16_t idx = 0;
    uint8_t checksum = Calc_CRC8(data, length);

    frame[idx++] = START_BYTE;

    for (uint16_t i = 0; i < length; i++) {
        uint8_t b = data[i];
        if (b == START_BYTE) {
            frame[idx++] = ESCAPE_BYTE;
            frame[idx++] = ESCAPE_AA;
        } else if (b == END_BYTE) {
            frame[idx++] = ESCAPE_BYTE;
            frame[idx++] = ESCAPE_55;
        } else if (b == ESCAPE_BYTE) {
            frame[idx++] = ESCAPE_BYTE;
            frame[idx++] = ESCAPE_7D;
        } else {
            frame[idx++] = b;
        }
    }

    // Append checksum (escaped if necessary)
    if (checksum == START_BYTE) {
        frame[idx++] = ESCAPE_BYTE;
        frame[idx++] = ESCAPE_AA;
    } else if (checksum == END_BYTE) {
        frame[idx++] = ESCAPE_BYTE;
        frame[idx++] = ESCAPE_55;
    } else if (checksum == ESCAPE_BYTE) {
        frame[idx++] = ESCAPE_BYTE;
        frame[idx++] = ESCAPE_7D;
    } else {
        frame[idx++] = checksum;
    }

    frame[idx++] = END_BYTE;

    return HAL_UART_Transmit(uart, frame, idx, 100);
}

void ProcessCommand(uint8_t* data, uint16_t length, uint8_t* response, uint16_t* responseLength) {
    if (length < 1) {
        response[0] = NAK;
        *responseLength = 1;
        return;
    }

    uint8_t cmd = data[0];
    *responseLength = 0;
    HAL_StatusTypeDef status;

    switch (cmd) {
        case CMD_UART_LOOPBACK:
            if (length >= 3) {
                uint8_t uart = data[1];
                const char* payload = (char*)&data[2];
                size_t payloadLen = length - 2;
                UART_HandleTypeDef *target = GetUartHandle(uart);

                // If target is the same active UART (connected to PC), loopback directly
                if (target == g_active_uart || target == NULL) {
                    response[0] = CMD_UART_LOOPBACK;
                    response[1] = ACK;
                    memcpy(&response[2], payload, payloadLen);
                    *responseLength = (uint16_t)(2 + payloadLen);
                } else {
                    // Physical loopback on target UART (e.g. UART7)
                    status = HAL_UART_Transmit(target, (uint8_t*)payload, payloadLen, 100);
                    if (status == HAL_OK) {
                        status = HAL_UART_Receive(target, &response[2], payloadLen, 100);
                    }
                    if (status == HAL_OK) {
                        response[0] = CMD_UART_LOOPBACK;
                        response[1] = ACK;
                        *responseLength = (uint16_t)(2 + payloadLen);
                    } else {
                        response[0] = CMD_UART_LOOPBACK;
                        response[1] = NAK;
                        *responseLength = 2;
                    }
                }
            } else {
                response[0] = CMD_UART_LOOPBACK;
                response[1] = NAK;
                *responseLength = 2;
            }
            break;

        case CMD_UART_TEST:
            {
                uint16_t payloadLen = (length > 1) ? (length - 1) : 0;
                response[0] = CMD_UART_TEST;
                response[1] = ACK;
                if (payloadLen > 0) {
                    memcpy(&response[2], &data[1], payloadLen);
                    *responseLength = (uint16_t)(2 + payloadLen);
                } else {
                    response[2] = 'H';
                    response[3] = 'I';
                    *responseLength = 4;
                }
            }
            break;

        case CMD_ADC_READ: // 0x60: 8-byte response frame (INA219 Bus Voltage in Millivolts)
            if (length >= 2) {
                uint8_t channel = data[1];
                uint8_t frame[8];
                BuildVoltageResponse8Byte(channel, frame);
                HAL_UART_Transmit(g_active_uart, frame, 8, 100);
                *responseLength = 0; // Handled directly, bypass generic framed sender
            } else {
                uint8_t frame[8];
                BuildVoltageResponse8Byte(0xFF, frame);
                HAL_UART_Transmit(g_active_uart, frame, 8, 100);
                *responseLength = 0;
            }
            break;

        case CMD_ADC_READ_RAW: // 0x10: Legacy raw format
            if (length >= 2) {
                uint8_t adc_num = data[1];
                uint16_t adc_val = (adc_num == 1) ? (uint16_t)ADC_Read(&hadc1) : (uint16_t)ADC_Read(&hadc2);
                response[0] = cmd;
                response[1] = ACK;
                response[2] = (uint8_t)((adc_val >> 8) & 0xFF);
                response[3] = (uint8_t)(adc_val & 0xFF);
                *responseLength = 4;
            } else {
                response[0] = cmd;
                response[1] = NAK;
                *responseLength = 2;
            }
            break;

        case CMD_DAC_WRITE:
            response[0] = CMD_DAC_WRITE;
            response[1] = ACK;
            *responseLength = 2;
            break;

        case CMD_CAN_TEST:
            response[0] = CMD_CAN_TEST;
            response[1] = ACK;
            *responseLength = 2;
            break;

        case CMD_GPIO_READ:
            if (length >= 3) {
                uint8_t port_no = data[1];
                uint8_t pin_no  = data[2];
                GPIO_TypeDef* port = GetGpioPort(port_no);
                if (port && pin_no <= 15) {
                    uint8_t val = (HAL_GPIO_ReadPin(port, (uint16_t)(1 << pin_no)) == GPIO_PIN_SET) ? 1 : 0;
                    response[0] = CMD_GPIO_READ;
                    response[1] = val;
                    *responseLength = 2;
                } else {
                    response[0] = CMD_GPIO_READ;
                    response[1] = NAK;
                    *responseLength = 2;
                }
            } else {
                response[0] = CMD_GPIO_READ;
                response[1] = NAK;
                *responseLength = 2;
            }
            break;

        case CMD_GPIO_WRITE:
            if (length >= 4) {
                uint8_t port_no = data[1];
                uint8_t pin_no  = data[2];
                uint8_t value   = data[3];
                // Safety guard: protect PA13 and PA14 (SWD debug)
                if ((port_no == 1 || port_no == 'A' || port_no == 'a') && (pin_no == 13 || pin_no == 14)) {
                    response[0] = CMD_GPIO_WRITE;
                    response[1] = NAK;
                    *responseLength = 2;
                    return;
                }
                GPIO_TypeDef* port = GetGpioPort(port_no);
                if (port && pin_no <= 15) {
                    HAL_GPIO_WritePin(port, (uint16_t)(1 << pin_no), value ? GPIO_PIN_SET : GPIO_PIN_RESET);
                    response[0] = CMD_GPIO_WRITE;
                    response[1] = ACK;
                    *responseLength = 2;
                } else {
                    response[0] = CMD_GPIO_WRITE;
                    response[1] = NAK;
                    *responseLength = 2;
                }
            } else {
                response[0] = CMD_GPIO_WRITE;
                response[1] = NAK;
                *responseLength = 2;
            }
            break;

        default:
            response[0] = cmd;
            response[1] = NAK;
            *responseLength = 2;
            break;
    }
}

static int HexCharVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int StrCaseEqual(const char* s1, const char* s2) {
    while (*s1 && *s2) {
        char c1 = (*s1 >= 'a' && *s1 <= 'z') ? (char)(*s1 - 32) : *s1;
        char c2 = (*s2 >= 'a' && *s2 <= 'z') ? (char)(*s2 - 32) : *s2;
        if (c1 != c2) return 0;
        s1++;
        s2++;
    }
    return (*s1 == '\0' && *s2 == '\0');
}

void ProcessAsciiCommand(char* input_str) {
    while (*input_str == ' ' || *input_str == '\t' || *input_str == '\r' || *input_str == '\n') input_str++;
    if (*input_str == '\0') return;

    int slen = (int)strlen(input_str);
    while (slen > 0 && (input_str[slen - 1] == ' ' || input_str[slen - 1] == '\t' || 
                        input_str[slen - 1] == '\r' || input_str[slen - 1] == '\n')) {
        input_str[--slen] = '\0';
    }
    if (slen == 0) return;

    // Quick text command triggers: "12V", "ADC1", "5V", "ADC2", "INA12", "INA5"
    if (StrCaseEqual(input_str, "12V") || StrCaseEqual(input_str, "ADC1") || StrCaseEqual(input_str, "INA12")) {
        uint16_t v_mv = 0;
        char out[64];
        if (INA219_ReadBusVoltage(INA219_ADDR_12V, &v_mv) == HAL_OK) {
            voltage_12v = (float)v_mv / 1000.0f;
            snprintf(out, sizeof(out), "12V Rail (INA219 0x40): %.2f V (%u mV) [ACK]\r\n", voltage_12v, v_mv);
        } else {
            snprintf(out, sizeof(out), "12V Rail (INA219 0x40): I2C Read Error [NAK]\r\n");
        }
        HAL_UART_Transmit(g_active_uart, (uint8_t*)out, strlen(out), 100);
        return;
    }
    if (StrCaseEqual(input_str, "5V") || StrCaseEqual(input_str, "ADC2") || StrCaseEqual(input_str, "INA5")) {
        uint16_t v_mv = 0;
        char out[64];
        if (INA219_ReadBusVoltage(INA219_ADDR_5V, &v_mv) == HAL_OK) {
            voltage_5v = (float)v_mv / 1000.0f;
            snprintf(out, sizeof(out), "5V Rail (INA219 on I2C2): %.2f V (%u mV) [ACK]\r\n", voltage_5v, v_mv);
        } else {
            snprintf(out, sizeof(out), "5V Rail (INA219 on I2C2): I2C Read Error [NAK]\r\n");
        }
        HAL_UART_Transmit(g_active_uart, (uint8_t*)out, strlen(out), 100);
        return;
    }

    // I2C Diagnostics and Scanner Commands
    if (StrCaseEqual(input_str, "SCAN") || StrCaseEqual(input_str, "I2C SCAN") || StrCaseEqual(input_str, "I2C")) {
        I2C_ScanBus(g_active_uart);
        return;
    }

    if (StrCaseEqual(input_str, "DIAG") || StrCaseEqual(input_str, "I2C DIAG") || StrCaseEqual(input_str, "PINS")) {
        I2C_DiagnosePins(g_active_uart);
        return;
    }

    if (StrCaseEqual(input_str, "SIM ON") || StrCaseEqual(input_str, "SIM") || StrCaseEqual(input_str, "MOCK ON")) {
        INA219_SetSimMode(1);
        const char *msg = ">>> SIMULATION MODE ENABLED: Virtual 12V (12.04V) and 5V (5.02V) active <<<\r\n";
        HAL_UART_Transmit(g_active_uart, (uint8_t*)msg, strlen(msg), 100);
        return;
    }

    if (StrCaseEqual(input_str, "SIM OFF") || StrCaseEqual(input_str, "MOCK OFF")) {
        INA219_SetSimMode(0);
        const char *msg = ">>> SIMULATION MODE DISABLED: Reading physical hardware <<<\r\n";
        HAL_UART_Transmit(g_active_uart, (uint8_t*)msg, strlen(msg), 100);
        return;
    }

    if (StrCaseEqual(input_str, "HELP") || StrCaseEqual(input_str, "?")) {
        const char *help = 
            "\r\n=== AVAILABLE COMMANDS ===\r\n"
            "  12V        : Read 12V Bus Voltage\r\n"
            "  5V         : Read 5V Bus Voltage\r\n"
            "  SCAN       : Scan I2C bus for connected sensors\r\n"
            "  DIAG       : Check SCL/SDA pin health and pull-ups\r\n"
            "  SIM ON     : Enable Virtual INA219 mode (test without hardware)\r\n"
            "  SIM OFF    : Disable Virtual mode (read real sensors)\r\n"
            "  HI / UART  : Run UART loopback test\r\n"
            "  AA 60 ...  : Send raw binary framed packet\r\n"
            "==========================\r\n\r\n";
        HAL_UART_Transmit(g_active_uart, (uint8_t*)help, strlen(help), 200);
        return;
    }

    // Direct "HI" or "HELLO" commands
    if (StrCaseEqual(input_str, "HI") || StrCaseEqual(input_str, "HELLO")) {
        HAL_UART_Transmit(g_active_uart, (uint8_t*)input_str, (uint16_t)strlen(input_str), 100);
        HAL_UART_Transmit(g_active_uart, (uint8_t*)"\r\n", 2, 100);
        return;
    }

    // Parse hex bytes if input contains hex pairs (e.g. "AA 30 01 48 45 4C 4C 4F 39 55")
    uint8_t hex_bytes[64];
    uint8_t num_hex = 0;
    for (int i = 0; input_str[i] != '\0' && num_hex < sizeof(hex_bytes); ) {
        while (input_str[i] == ' ' || input_str[i] == '\t' || input_str[i] == ',' || input_str[i] == ':') i++;
        if (input_str[i] == '\0') break;
        if (input_str[i] == '0' && (input_str[i+1] == 'x' || input_str[i+1] == 'X')) i += 2;
        int h1 = HexCharVal(input_str[i]);
        if (h1 < 0) break;
        int h2 = HexCharVal(input_str[i+1]);
        if (h2 < 0) {
            hex_bytes[num_hex++] = (uint8_t)h1;
            i++;
        } else {
            hex_bytes[num_hex++] = (uint8_t)((h1 << 4) | h2);
            i += 2;
        }
    }

    if (num_hex >= 3 && hex_bytes[0] == START_BYTE && hex_bytes[num_hex - 1] == END_BYTE) {
        // Unescape packet
        uint8_t unescaped[64];
        uint8_t u_len = 0;
        for (uint8_t i = 1; i < num_hex - 1; i++) {
            if (hex_bytes[i] == ESCAPE_BYTE && i + 1 < num_hex - 1) {
                i++;
                if (hex_bytes[i] == ESCAPE_AA) unescaped[u_len++] = START_BYTE;
                else if (hex_bytes[i] == ESCAPE_55) unescaped[u_len++] = END_BYTE;
                else if (hex_bytes[i] == ESCAPE_7D) unescaped[u_len++] = ESCAPE_BYTE;
                else unescaped[u_len++] = hex_bytes[i];
            } else {
                unescaped[u_len++] = hex_bytes[i];
            }
        }

        if (u_len >= 2) {
            uint16_t commandLength = u_len - 1; // last byte is checksum
            if (unescaped[0] == CMD_ADC_READ) {
                uint8_t channel = (commandLength >= 2) ? unescaped[1] : 0xFF;
                uint8_t frame[8];
                BuildVoltageResponse8Byte(channel, frame);
                char hex_out[64];
                uint16_t h_idx = 0;
                for (uint16_t j = 0; j < 8; j++) {
                    sprintf(&hex_out[h_idx], "%02X ", frame[j]);
                    h_idx += 3;
                }
                if (h_idx > 0) hex_out[h_idx - 1] = '\r';
                hex_out[h_idx++] = '\n';
                hex_out[h_idx] = '\0';
                HAL_UART_Transmit(g_active_uart, (uint8_t*)hex_out, h_idx, 100);
                return;
            }

            uint8_t response[256];
            uint16_t responseLength = 0;
            ProcessCommand(unescaped, commandLength, response, &responseLength);

            // Transmit framed response as ASCII hex string with \r\n
            uint8_t framed[256];
            uint16_t f_idx = 0;
            uint8_t chk = Calc_CRC8(response, responseLength);
            framed[f_idx++] = START_BYTE;
            for (uint16_t j = 0; j < responseLength; j++) {
                uint8_t b = response[j];
                if (b == START_BYTE) { framed[f_idx++] = ESCAPE_BYTE; framed[f_idx++] = ESCAPE_AA; }
                else if (b == END_BYTE) { framed[f_idx++] = ESCAPE_BYTE; framed[f_idx++] = ESCAPE_55; }
                else if (b == ESCAPE_BYTE) { framed[f_idx++] = ESCAPE_BYTE; framed[f_idx++] = ESCAPE_7D; }
                else { framed[f_idx++] = b; }
            }
            if (chk == START_BYTE) { framed[f_idx++] = ESCAPE_BYTE; framed[f_idx++] = ESCAPE_AA; }
            else if (chk == END_BYTE) { framed[f_idx++] = ESCAPE_BYTE; framed[f_idx++] = ESCAPE_55; }
            else if (chk == ESCAPE_BYTE) { framed[f_idx++] = ESCAPE_BYTE; framed[f_idx++] = ESCAPE_7D; }
            else { framed[f_idx++] = chk; }
            framed[f_idx++] = END_BYTE;

            char hex_out[512];
            uint16_t h_idx = 0;
            for (uint16_t j = 0; j < f_idx; j++) {
                sprintf(&hex_out[h_idx], "%02X ", framed[j]);
                h_idx += 3;
            }
            if (h_idx > 0) hex_out[h_idx - 1] = '\r';
            hex_out[h_idx++] = '\n';
            hex_out[h_idx] = '\0';
            HAL_UART_Transmit(g_active_uart, (uint8_t*)hex_out, h_idx, 100);
            return;
        }
    }

    // Default Text Echo: echo input back directly
    HAL_UART_Transmit(g_active_uart, (uint8_t*)input_str, (uint16_t)strlen(input_str), 100);
    HAL_UART_Transmit(g_active_uart, (uint8_t*)"\r\n", 2, 100);
}

void ResetParser(UartRxCtx_t *ctx) {
    ctx->buffer_index = 0;
    ctx->checksum = 0;
    ctx->state = State_WaitingForStart;
}

void FlushRxLineCtx(UartRxCtx_t *ctx) {
    if (ctx->line_idx > 0) {
        ctx->line_buf[ctx->line_idx] = '\0';
        g_active_uart = ctx->huart;
        ProcessAsciiCommand(ctx->line_buf);
        ctx->line_idx = 0;
    }
}

void ProcessRxByteCtx(UartRxCtx_t *ctx, uint8_t byte) {
    g_active_uart = ctx->huart;
    ctx->last_rx_tick = HAL_GetTick();

    // 1. Binary Packet State Machine (matching user's CommandProcessor)
    switch (ctx->state) {
        case State_WaitingForStart:
            if (byte == START_BYTE) {
                ResetParser(ctx);
                ctx->state = State_Receiving;
                return;
            }
            break;

        case State_Receiving:
            if (byte == ESCAPE_BYTE) {
                ctx->state = State_EscapeNext;
                return;
            } else if (byte == END_BYTE) {
                if (ctx->buffer_index >= 2) {
                    uint16_t commandLength = ctx->buffer_index - 1; // last byte was CRC-8
                    uint8_t receivedCRC = ctx->buffer[commandLength];
                    (void)receivedCRC;

                    uint8_t response[256];
                    uint16_t responseLength = 0;
                    ProcessCommand(ctx->buffer, commandLength, response, &responseLength);
                    if (responseLength > 0) {
                        USART_SendFramedBuffer(ctx->huart, response, responseLength);
                    }
                }
                ResetParser(ctx);
                return;
            } else {
                if (ctx->buffer_index < sizeof(ctx->buffer)) {
                    ctx->buffer[ctx->buffer_index++] = byte;
                }
                return;
            }
            break;

        case State_EscapeNext:
            switch (byte) {
                case ESCAPE_AA: byte = 0xAA; break;
                case ESCAPE_55: byte = 0x55; break;
                case ESCAPE_7D: byte = 0x7D; break;
                default:
                    ResetParser(ctx);
                    return;
            }
            if (ctx->buffer_index < sizeof(ctx->buffer)) {
                ctx->buffer[ctx->buffer_index++] = byte;
            }
            ctx->state = State_Receiving;
            return;
    }

    // 2. ASCII text / UTF-8 string buffering (when not in a binary packet)
    if (byte == '\r' || byte == '\n') {
        FlushRxLineCtx(ctx);
    } else if (byte >= 0x20 && byte <= 0x7E) {
        if (ctx->line_idx < sizeof(ctx->line_buf) - 1) {
            ctx->line_buf[ctx->line_idx++] = (char)byte;
            ctx->line_buf[ctx->line_idx] = '\0';
        }
    }
}

/**
  * @brief UART7 Initialization Function
  * @param None
  * @retval None
  */
void MX_UART7_Init(void)
{
  huart7.Instance = UART7;
  huart7.Init.BaudRate = 115200;
  huart7.Init.WordLength = UART_WORDLENGTH_8B;
  huart7.Init.StopBits = UART_STOPBITS_1;
  huart7.Init.Parity = UART_PARITY_NONE;
  huart7.Init.Mode = UART_MODE_TX_RX;
  huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}
