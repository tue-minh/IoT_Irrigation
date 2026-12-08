/**
  ******************************************************************************
  * @file    aht30.h
  * @brief   Driver header for AHT30 / AHT20 Temperature & Humidity I2C Sensor.
  ******************************************************************************
  */

#ifndef __AHT30_H__
#define __AHT30_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

#define AHT30_I2C_ADDR          (0x38 << 1)   /* 7-bit 0x38 -> 8-bit 0x70 */

/**
 * @brief  Initialize the AHT30 sensor on specified I2C bus.
 * @param  hi2c Pointer to I2C handle (e.g. &hi2c1)
 * @retval true if sensor detected and calibrated, false otherwise
 */
bool aht30_init(I2C_HandleTypeDef *hi2c);

/**
 * @brief  Trigger an AHT30 measurement (non-blocking, wait >=80ms before calling aht30_fetch).
 */
bool aht30_trigger(I2C_HandleTypeDef *hi2c);

/**
 * @brief  Read previously triggered AHT30 measurement (non-blocking).
 */
bool aht30_fetch(I2C_HandleTypeDef *hi2c, float *temp_c, float *rh_pct);

/**
 * @brief  Trigger measurement and read Temperature and Relative Humidity (blocking ~80ms).
 * @param  hi2c Pointer to I2C handle
 * @param  temp_c Output pointer for Temperature in Celsius
 * @param  rh_pct Output pointer for Relative Humidity in % (0 - 100)
 * @retval true if read successful, false on I2C error or sensor timeout
 */
bool aht30_read(I2C_HandleTypeDef *hi2c, float *temp_c, float *rh_pct);

/**
 * @brief  Check if AHT30 is currently detected on the I2C bus.
 */
bool aht30_is_present(void);

#ifdef __cplusplus
}
#endif

#endif /* __AHT30_H__ */
