/**
  ******************************************************************************
  * @file           : ina219.c
  * @brief          : INA219 I2C digital voltage sensor driver for 12V and 5V rails.
  *                   Focuses purely on BUS VOLTAGE measurement.
  ******************************************************************************
  */

#include "ina219.h"
#include "uart.h"

I2C_HandleTypeDef *g_ina219_i2c = &hi2c2; // Default to active I2C2
I2C_HandleTypeDef *g_ina219_i2c_12v = &hi2c1; // I2C1 (PB6/PB7) for 12V
I2C_HandleTypeDef *g_ina219_i2c_5v  = &hi2c2; // I2C2 (PF1/PF0) for 5V
uint16_t g_ina219_addr_12v = INA219_ADDR_12V; // 0x80
uint16_t g_ina219_addr_5v  = INA219_ADDR_12V; // 0x80 on I2C2 (no A0 pad)

HAL_StatusTypeDef INA219_InitBus(I2C_HandleTypeDef *hi2c, uint16_t dev_addr)
{
    uint8_t tx[3];
    tx[0] = INA219_REG_CONFIG;
    tx[1] = (uint8_t)((INA219_CONFIG_DEFAULT >> 8) & 0xFF);
    tx[2] = (uint8_t)(INA219_CONFIG_DEFAULT & 0xFF);

    if (hi2c == NULL) {
        hi2c = &hi2c2;
    }
    return HAL_I2C_Master_Transmit(hi2c, dev_addr, tx, 3, 50);
}

/**
  * @brief  Initializes a specific INA219 sensor module.
  * @param  dev_addr: 8-bit HAL I2C address (e.g. INA219_ADDR_12V or INA219_ADDR_5V)
  * @retval HAL status
  */
HAL_StatusTypeDef INA219_Init(uint16_t dev_addr)
{
    if (dev_addr == INA219_ADDR_5V || dev_addr == 0x82) {
        return INA219_InitBus(g_ina219_i2c_5v, g_ina219_addr_5v);
    }
    return INA219_InitBus(g_ina219_i2c_12v, g_ina219_addr_12v);
}

/**
  * @brief  Initializes both 12V and 5V INA219 modules.
  *         Maps 12V to I2C1 (PB6/PB7) and 5V to I2C2 (PF1/PF0).
  * @retval HAL status (HAL_OK if at least one sensor acknowledges)
  */
HAL_StatusTypeDef INA219_InitAll(void)
{
    uint8_t found = 0;

    // 1. Check I2C1 (PB6 SCL, PB7 SDA) for 12V Rail
    if (HAL_I2C_IsDeviceReady(&hi2c1, INA219_ADDR_12V, 2, 20) == HAL_OK) {
        g_ina219_i2c_12v = &hi2c1;
        g_ina219_addr_12v = INA219_ADDR_12V;
        INA219_InitBus(g_ina219_i2c_12v, g_ina219_addr_12v);
        found++;
    }

    // 2. Check I2C2 (PF1 SCL, PF0 SDA)
    if (HAL_I2C_IsDeviceReady(&hi2c2, INA219_ADDR_12V, 2, 20) == HAL_OK) {
        // If I2C1 is not connected, map I2C2 as 12V too!
        if (found == 0) {
            g_ina219_i2c_12v = &hi2c2;
            g_ina219_addr_12v = INA219_ADDR_12V;
        }
        g_ina219_i2c_5v = &hi2c2;
        g_ina219_addr_5v = INA219_ADDR_12V;
        INA219_InitBus(&hi2c2, INA219_ADDR_12V);
        found++;
    } else if (HAL_I2C_IsDeviceReady(&hi2c2, INA219_ADDR_5V, 2, 20) == HAL_OK) {
        g_ina219_i2c_5v = &hi2c2;
        g_ina219_addr_5v = INA219_ADDR_5V;
        INA219_InitBus(g_ina219_i2c_5v, g_ina219_addr_5v);
        found++;
    }

    g_ina219_i2c = (g_ina219_i2c_12v != NULL) ? g_ina219_i2c_12v : &hi2c1;
    return (found > 0) ? HAL_OK : HAL_ERROR;
}

static uint8_t g_sim_mode = 0; // 0 = Physical Hardware, 1 = Virtual Simulation

void INA219_SetSimMode(uint8_t enable)
{
    g_sim_mode = enable;
}

uint8_t INA219_GetSimMode(void)
{
    return g_sim_mode;
}

/**
  * @brief  Scans the I2C bus for any connected devices and prints findings to UART.
  */
void I2C_ScanBus(UART_HandleTypeDef *huart)
{
    char msg[128];
    snprintf(msg, sizeof(msg), "\r\n========== I2C BUS SCANNER ==========\r\nScanning I2C1 (PB6 SCL, PB7 SDA) & I2C2 (PF1 SCL, PF0 SDA)...\r\n");
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);

    uint8_t count1 = 0, count2 = 0;

    // Scan I2C1
    snprintf(msg, sizeof(msg), "[I2C1 - PB6/PB7]:\r\n");
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
    for (uint8_t addr = 1; addr < 128; addr++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 10) == HAL_OK) {
            snprintf(msg, sizeof(msg), "  -> Found device at 7-bit Address: 0x%02X", addr);
            if (addr == 0x40) strcat(msg, " (INA219 #1: 12V Rail)");
            else if (addr == 0x41) strcat(msg, " (INA219 #2: 5V Rail)");
            strcat(msg, "\r\n");
            HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
            count1++;
        }
    }
    if (count1 == 0) {
        snprintf(msg, sizeof(msg), "  -> No I2C devices responded on I2C1.\r\n");
        HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
    }

    // Scan I2C2
    snprintf(msg, sizeof(msg), "[I2C2 - PF1/PF0]:\r\n");
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
    for (uint8_t addr = 1; addr < 128; addr++) {
        if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(addr << 1), 2, 10) == HAL_OK) {
            snprintf(msg, sizeof(msg), "  -> Found device at 7-bit Address: 0x%02X", addr);
            if (addr == 0x40) strcat(msg, " (INA219 #1: 12V Rail)");
            else if (addr == 0x41) strcat(msg, " (INA219 #2: 5V Rail)");
            strcat(msg, "\r\n");
            HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
            count2++;
        }
    }
    if (count2 == 0) {
        snprintf(msg, sizeof(msg), "  -> No I2C devices responded on I2C2.\r\n");
        HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
    }

    snprintf(msg, sizeof(msg), "Scan complete. Total detected: %u devices.\r\n=====================================\r\n\r\n", count1 + count2);
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
}

/**
  * @brief  Checks the electrical line states of I2C pins (Pull-up health).
  */
void I2C_DiagnosePins(UART_HandleTypeDef *huart)
{
    char msg[128];
    uint8_t scl_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
    uint8_t sda_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);

    snprintf(msg, sizeof(msg), "\r\n--- I2C1 Pin Diagnostics (PB6 SCL, PB7 SDA) ---\r\n");
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);

    snprintf(msg, sizeof(msg), "SCL (PB6) Level: %s (%s)\r\n", 
             scl_state ? "HIGH (3.3V)" : "LOW (0V)",
             scl_state ? "OK: Pull-up active" : "WARNING: Pulled down or shorted");
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);

    snprintf(msg, sizeof(msg), "SDA (PB7) Level: %s (%s)\r\n", 
             sda_state ? "HIGH (3.3V)" : "LOW (0V)",
             sda_state ? "OK: Pull-up active" : "WARNING: Pulled down or shorted");
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);

    if (scl_state && sda_state) {
        snprintf(msg, sizeof(msg), "Status: I2C hardware bus lines are IDLE HIGH. Ready for communication.\r\n\r\n");
    } else {
        snprintf(msg, sizeof(msg), "Note: If lines are LOW, verify 4.7k pull-up resistors or check for shorts to GND.\r\n\r\n");
    }
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 200);
}

/**
  * @brief  Reads the Bus Voltage register from the INA219.
  *         If simulation mode is active, generates realistic 12V and 5V test voltages.
  */
HAL_StatusTypeDef INA219_ReadBusVoltage(uint16_t dev_addr, uint16_t *voltage_mV)
{
    if (voltage_mV == NULL) {
        return HAL_ERROR;
    }

    // Simulation / Demo Mode (when physical INA219 is not connected)
    if (g_sim_mode) {
        if (dev_addr == INA219_ADDR_12V || dev_addr == 0x01) {
            *voltage_mV = 12040; // 12.04 V
            return HAL_OK;
        } else {
            *voltage_mV = 5020;  // 5.02 V
            return HAL_OK;
        }
    }

    I2C_HandleTypeDef *target_i2c = g_ina219_i2c_12v;
    uint16_t target_addr = g_ina219_addr_12v;

    // Route 5V rail / Channel 2 to I2C2 (PF1/PF0)
    if (dev_addr == INA219_ADDR_5V || dev_addr == 0x41 || dev_addr == 0x82 || dev_addr == 0x02) {
        target_i2c = (g_ina219_i2c_5v != NULL) ? g_ina219_i2c_5v : &hi2c2;
        target_addr = g_ina219_addr_5v;
    }

    uint8_t reg = INA219_REG_BUSVOLTAGE;
    uint8_t rx[2];

    if (target_i2c == NULL) {
        target_i2c = &hi2c2;
    }

    // 1. Point to Bus Voltage Register (0x02)
    if (HAL_I2C_Master_Transmit(target_i2c, target_addr, &reg, 1, 50) != HAL_OK) {
        // Fallback retry on alternate address (0x80) or alternate bus
        if (HAL_I2C_Master_Transmit(target_i2c, 0x80, &reg, 1, 50) == HAL_OK) {
            target_addr = 0x80;
        } else {
            I2C_HandleTypeDef *alt_i2c = (target_i2c == &hi2c1) ? &hi2c2 : &hi2c1;
            if (HAL_I2C_Master_Transmit(alt_i2c, target_addr, &reg, 1, 50) == HAL_OK) {
                target_i2c = alt_i2c;
            } else if (HAL_I2C_Master_Transmit(alt_i2c, 0x80, &reg, 1, 50) == HAL_OK) {
                target_i2c = alt_i2c;
                target_addr = 0x80;
            } else {
                return HAL_ERROR;
            }
        }
    }

    // 2. Read 16-bit register value
    if (HAL_I2C_Master_Receive(target_i2c, target_addr, rx, 2, 50) != HAL_OK) {
        return HAL_ERROR;
    }

    // INA219 Bus Voltage Register format:
    // Bits [15:3] = Voltage data (13 bits), LSB = 4 mV
    // Bit 2 = CNVR (Conversion Ready)
    // Bit 1 = OVF  (Math Overflow)
    // Bit 0 = Reserved
    uint16_t raw = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    *voltage_mV = (uint16_t)((raw >> 3) * 4);

    return HAL_OK;
}

/**
  * @brief  Builds the 8-byte voltage response packet for UART communication.
  *         Packet Format: [0xAA, 0x60, CHANNEL, STATUS, MV_MSB, MV_LSB, CRC8, 0x55]
  * @param  channel: 0x01 (12V Rail) or 0x02 (5V Rail)
  * @param  frame: 8-byte destination array
  */
void BuildVoltageResponse8Byte(uint8_t channel, uint8_t frame[8])
{
    uint16_t volt_mV = 0;
    uint8_t status_byte = 0x00; // 0x00 = ACK, 0xFF = NAK
    uint16_t dev_addr = 0;

    if (channel == INA219_CH_12V || channel == 0x40 || channel == 0x01) {
        dev_addr = INA219_ADDR_12V;
    } else if (channel == INA219_CH_5V || channel == 0x41 || channel == 0x02) {
        dev_addr = INA219_ADDR_5V;
    } else {
        status_byte = 0xFF; // Invalid channel NAK
    }

    if (status_byte == 0x00) {
        if (INA219_ReadBusVoltage(dev_addr, &volt_mV) != HAL_OK) {
            status_byte = 0xFF; // I2C communication error NAK
            volt_mV = 0;
        }
    }

    frame[0] = START_BYTE;                      // 0xAA
    frame[1] = CMD_ADC_READ;                    // 0x60 (Read Voltage)
    frame[2] = channel;                         // 0x01 or 0x02
    frame[3] = status_byte;                     // 0x00 (ACK) or 0xFF (NAK)
    frame[4] = (uint8_t)((volt_mV >> 8) & 0xFF);// MV_MSB (Millivolts High Byte)
    frame[5] = (uint8_t)(volt_mV & 0xFF);       // MV_LSB (Millivolts Low Byte)
    frame[6] = Calc_CRC8(&frame[1], 5);         // CRC-8 over bytes 1 through 5
    frame[7] = END_BYTE;                        // 0x55
}
