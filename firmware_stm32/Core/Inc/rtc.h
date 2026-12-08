/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.h
  * @brief   This file contains all the function prototypes for
  *          the rtc.c file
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
#ifndef __RTC_H__
#define __RTC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
/* USER CODE END Includes */

extern RTC_HandleTypeDef hrtc;

/* USER CODE BEGIN Private defines */
#define RTC_BKP_INIT_FLAG       0x32F2   /* Flag stored in RTC_BKP_DR1 indicating RTC is initialized */
#define RTC_BKP_SYNC_FLAG       0x594E   /* Flag stored in RTC_BKP_DR2 indicating time has been synced from cloud */
/* USER CODE END Private defines */

void MX_RTC_Init(void);

/* USER CODE BEGIN Prototypes */
/**
 * @brief  Check if RTC date/time has been synchronized from network/MQTT.
 */
bool rtc_is_synced(void);

/**
 * @brief  Read current RTC Time and Date registers.
 *         (Unlocks shadow registers according to STM32 reference manual).
 */
bool rtc_get_time_date(RTC_TimeTypeDef *sTime, RTC_DateTypeDef *sDate);

/**
 * @brief  Format current RTC time as "HH:MM:SS" (e.g. "08:15:30").
 */
void rtc_get_time_str(char *buf, size_t max_len);

/**
 * @brief  Format current RTC date & time as ISO-8601 (e.g. "2026-11-13T08:15:30+07:00").
 */
void rtc_get_iso_str(char *buf, size_t max_len);

/**
 * @brief  Calculate current Unix epoch timestamp (seconds since 1970 UTC).
 */
uint32_t rtc_get_epoch(void);

/**
 * @brief  Set STM32 hardware RTC date and time directly.
 * @param  year    Full year (e.g. 2026)
 * @param  month   Month (1 - 12)
 * @param  day     Day of month (1 - 31)
 * @param  hour    Hours (0 - 23)
 * @param  min     Minutes (0 - 59)
 * @param  sec     Seconds (0 - 59)
 * @retval true on success, false on error
 */
bool rtc_set_datetime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min, uint8_t sec);

/**
 * @brief  Set STM32 hardware RTC from Unix epoch timestamp (seconds).
 * @param  epoch    Unix epoch timestamp in seconds
 * @param  tz_hours Timezone offset in hours (e.g. +7 for Vietnam)
 * @retval true on success, false on error
 */
bool rtc_set_epoch(uint32_t epoch, int8_t tz_hours);

/**
 * @brief  Set STM32 hardware RTC from ISO-8601 string (e.g. "2026-11-13T08:00:00+07:00").
 * @param  iso_str ISO timestamp string
 * @retval true on success, false on error
 */
bool rtc_set_iso(const char *iso_str);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __RTC_H__ */

