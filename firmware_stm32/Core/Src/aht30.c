/**
  ******************************************************************************
  * @file    aht30.c
  * @brief   Implementation of AHT30 / AHT20 Temperature & Humidity I2C Driver.
  ******************************************************************************
  */

#include "aht30.h"
#include <string.h>

#define AHT30_CMD_INIT          0xBE
#define AHT30_CMD_TRIGGER       0xAC
#define AHT30_CMD_SOFTRESET     0xBA
#define AHT30_STATUS_BUSY       0x80
#define AHT30_STATUS_CALIBRATED 0x08

static bool s_aht30_detected = false;

static uint8_t aht30_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x31);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

bool aht30_init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) return false;

    /* 1. Check if device is responding on I2C bus */
    if (HAL_I2C_IsDeviceReady(hi2c, AHT30_I2C_ADDR, 3, 100) != HAL_OK) {
        s_aht30_detected = false;
        return false;
    }

    /* 2. Soft reset */
    uint8_t reset_cmd = AHT30_CMD_SOFTRESET;
    HAL_I2C_Master_Transmit(hi2c, AHT30_I2C_ADDR, &reset_cmd, 1, 50);
    HAL_Delay(20);

    /* 3. Check calibration status */
    uint8_t status = 0;
    if (HAL_I2C_Master_Receive(hi2c, AHT30_I2C_ADDR, &status, 1, 50) == HAL_OK) {
        if ((status & AHT30_STATUS_CALIBRATED) == 0) {
            /* Send calibration initialization sequence */
            uint8_t init_cmd[3] = {AHT30_CMD_INIT, 0x08, 0x00};
            HAL_I2C_Master_Transmit(hi2c, AHT30_I2C_ADDR, init_cmd, 3, 50);
            HAL_Delay(10);
        }
    }

    s_aht30_detected = true;
    return true;
}

bool aht30_trigger(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) return false;

    if (!s_aht30_detected) {
        if (!aht30_init(hi2c)) {
            return false;
        }
    }

    uint8_t trigger_cmd[3] = {AHT30_CMD_TRIGGER, 0x33, 0x00};
    if (HAL_I2C_Master_Transmit(hi2c, AHT30_I2C_ADDR, trigger_cmd, 3, 100) != HAL_OK) {
        s_aht30_detected = false;
        return false;
    }
    return true;
}

bool aht30_fetch(I2C_HandleTypeDef *hi2c, float *temp_c, float *rh_pct)
{
    if (hi2c == NULL || temp_c == NULL || rh_pct == NULL) return false;

    uint8_t buf[7] = {0};
    if (HAL_I2C_Master_Receive(hi2c, AHT30_I2C_ADDR, buf, 7, 100) != HAL_OK) {
        s_aht30_detected = false;
        return false;
    }

    if (buf[0] & AHT30_STATUS_BUSY) {
        return false;
    }
    if (aht30_crc8(buf, 6) != buf[6]) {
        return false;
    }

    uint32_t raw_rh = ((uint32_t)buf[1] << 12) | ((uint32_t)buf[2] << 4) | ((uint32_t)buf[3] >> 4);
    uint32_t raw_temp = (((uint32_t)buf[3] & 0x0F) << 16) | ((uint32_t)buf[4] << 8) | (uint32_t)buf[5];
    if (raw_rh == 0 && raw_temp == 0) {
        return false; /* Bus pulled low by EMI */
    }

    float humidity = ((float)raw_rh * 100.0f) / 1048576.0f;
    if (humidity < 0.0f)   humidity = 0.0f;
    if (humidity > 100.0f) humidity = 100.0f;

    float temperature = (((float)raw_temp * 200.0f) / 1048576.0f) - 50.0f;
    if (temperature < -10.0f || temperature > 80.0f) {
        return false;
    }

    *rh_pct = humidity;
    *temp_c = temperature;
    return true;
}

bool aht30_read(I2C_HandleTypeDef *hi2c, float *temp_c, float *rh_pct)
{
    if (!aht30_trigger(hi2c)) {
        return false;
    }
    HAL_Delay(80);
    return aht30_fetch(hi2c, temp_c, rh_pct);
}

bool aht30_is_present(void)
{
    return s_aht30_detected;
}
