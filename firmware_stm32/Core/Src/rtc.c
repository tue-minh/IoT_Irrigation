/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.c
  * @brief   This file provides code for the configuration
  *          of the RTC instances.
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
#include "rtc.h"

/* USER CODE BEGIN 0 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

/* Forward declaration for weekday calculation */
static uint8_t calc_weekday(uint16_t y, uint8_t m, uint8_t d)
{
    static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) y -= 1;
    int w = (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7;
    if (w == 0) return RTC_WEEKDAY_SUNDAY;
    return (uint8_t)w;
}

/* Fast Howard Hinnant algorithm: converts Unix epoch seconds to civil date/time */
static void epoch_to_datetime(uint32_t epoch, int8_t tz_hours,
                              uint16_t *year, uint8_t *month, uint8_t *day,
                              uint8_t *hour, uint8_t *minute, uint8_t *second)
{
    int64_t z = (int64_t)epoch + ((int64_t)tz_hours * 3600);
    if (z < 0) z = 0;

    *second = (uint8_t)(z % 60);
    z /= 60;
    *minute = (uint8_t)(z % 60);
    z /= 60;
    *hour = (uint8_t)(z % 24);
    int32_t days = (int32_t)(z / 24);

    days += 719468;
    int32_t era = (days >= 0 ? days : days - 146096) / 146097;
    uint32_t doe = (uint32_t)(days - era * 146097);
    uint32_t yoe = (doe - doe/1460 + doe/36524 - doe/146096) / 365;
    int32_t y = (int32_t)yoe + era * 400;
    uint32_t doy = doe - (365*yoe + yoe/4 - yoe/100);
    uint32_t mp = (5*doy + 2)/153;
    uint32_t d = doy - (153*mp+2)/5 + 1;
    uint32_t m = mp < 10 ? mp + 3 : mp - 9;
    y += (m <= 2);

    *year = (uint16_t)y;
    *month = (uint8_t)m;
    *day = (uint8_t)d;
}

/* Fast Howard Hinnant algorithm: converts civil date/time to Unix epoch seconds */
static uint32_t datetime_to_epoch(uint16_t year, uint8_t month, uint8_t day,
                                 uint8_t hour, uint8_t minute, uint8_t second,
                                 int8_t tz_hours)
{
    int32_t y = year;
    int32_t m = month;
    if (m <= 2) {
        y -= 1;
        m += 12;
    }
    int32_t era = (y >= 0 ? y : y - 399) / 400;
    uint32_t yoe = (uint32_t)(y - era * 400);
    uint32_t doy = (153 * (m - 3) + 2) / 5 + day - 1;
    uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int32_t days = era * 146097 + (int32_t)doe - 719468;

    int64_t epoch = (int64_t)days * 86400 + hour * 3600 + minute * 60 + second;
    epoch -= ((int64_t)tz_hours * 3600);
    return (uint32_t)epoch;
}
/* USER CODE END 0 */

RTC_HandleTypeDef hrtc;

/* RTC init function */
void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) == RTC_BKP_INIT_FLAG)
  {
    RTC_TimeTypeDef curTime = {0};
    RTC_DateTypeDef curDate = {0};
    if (rtc_is_synced() || (rtc_get_time_date(&curTime, &curDate) && curDate.Year >= 26)) {
      return; /* RTC already has valid/synced time, preserve it! */
    }
  }
  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */
  /* Set offline fallback date/time inside USER CODE so CubeMX never overwrites it: 2026-12-06 20:21:20 */
  sTime.Hours          = 20;
  sTime.Minutes        = 21;
  sTime.Seconds        = 20;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  (void)HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);

  sDate.WeekDay        = RTC_WEEKDAY_SUNDAY;
  sDate.Month          = RTC_MONTH_DECEMBER;
  sDate.Date           = 6;
  sDate.Year           = 26;
  (void)HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

  HAL_PWR_EnableBkUpAccess();
  HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, RTC_BKP_INIT_FLAG);
  /* USER CODE END RTC_Init 2 */

}

void HAL_RTC_MspInit(RTC_HandleTypeDef* rtcHandle)
{

  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(rtcHandle->Instance==RTC)
  {
  /* USER CODE BEGIN RTC_MspInit 0 */

  /* USER CODE END RTC_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_RTC;
    PeriphClkInitStruct.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* RTC clock enable */
    __HAL_RCC_RTC_ENABLE();
  /* USER CODE BEGIN RTC_MspInit 1 */
  HAL_PWR_EnableBkUpAccess();
  /* USER CODE END RTC_MspInit 1 */
  }
}

void HAL_RTC_MspDeInit(RTC_HandleTypeDef* rtcHandle)
{

  if(rtcHandle->Instance==RTC)
  {
  /* USER CODE BEGIN RTC_MspDeInit 0 */

  /* USER CODE END RTC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_RTC_DISABLE();
  /* USER CODE BEGIN RTC_MspDeInit 1 */

  /* USER CODE END RTC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
bool rtc_is_synced(void)
{
    return (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR2) == RTC_BKP_SYNC_FLAG);
}

bool rtc_get_time_date(RTC_TimeTypeDef *sTime, RTC_DateTypeDef *sDate)
{
    if (sTime == NULL || sDate == NULL) return false;

    /* Per ST RM0368: Must read Time first, then Date to unlock shadow registers */
    if (HAL_RTC_GetTime(&hrtc, sTime, RTC_FORMAT_BIN) != HAL_OK) {
        return false;
    }
    if (HAL_RTC_GetDate(&hrtc, sDate, RTC_FORMAT_BIN) != HAL_OK) {
        return false;
    }
    return true;
}

void rtc_get_time_str(char *buf, size_t max_len)
{
    if (buf == NULL || max_len == 0) return;

    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    if (rtc_get_time_date(&sTime, &sDate)) {
        snprintf(buf, max_len, "%02u:%02u:%02u", sTime.Hours, sTime.Minutes, sTime.Seconds);
    } else {
        snprintf(buf, max_len, "08:00:00");
    }
}

void rtc_get_iso_str(char *buf, size_t max_len)
{
    if (buf == NULL || max_len == 0) return;

    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    if (rtc_get_time_date(&sTime, &sDate)) {
        uint16_t full_year = 2000 + sDate.Year;
        snprintf(buf, max_len, "%04u-%02u-%02uT%02u:%02u:%02u+07:00",
                 full_year, sDate.Month, sDate.Date,
                 sTime.Hours, sTime.Minutes, sTime.Seconds);
    } else {
        snprintf(buf, max_len, "2026-11-13T08:00:00+07:00");
    }
}

uint32_t rtc_get_epoch(void)
{
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    if (rtc_get_time_date(&sTime, &sDate)) {
        uint16_t full_year = 2000 + sDate.Year;
        return datetime_to_epoch(full_year, sDate.Month, sDate.Date,
                                 sTime.Hours, sTime.Minutes, sTime.Seconds, 7);
    }
    return 1794531600;
}

bool rtc_set_datetime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min, uint8_t sec)
{
    if (year >= 2000) year -= 2000;
    if (month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || min > 59 || sec > 59) {
        return false;
    }

    RTC_TimeTypeDef sTime = {0};
    sTime.Hours = hour;
    sTime.Minutes = min;
    sTime.Seconds = sec;
    sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
    sTime.StoreOperation = RTC_STOREOPERATION_RESET;

    RTC_DateTypeDef sDate = {0};
    sDate.Year = (uint8_t)year;
    sDate.Month = month;
    sDate.Date = day;
    sDate.WeekDay = calc_weekday(2000 + year, month, day);

    /* Write to hardware RTC */
    if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK) {
        return false;
    }
    if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK) {
        return false;
    }

    /* Mark RTC as initialized and synchronized in backup registers */
    HAL_PWR_EnableBkUpAccess();
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, RTC_BKP_INIT_FLAG);
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR2, RTC_BKP_SYNC_FLAG);

    return true;
}

bool rtc_set_epoch(uint32_t epoch, int8_t tz_hours)
{
    if (epoch < 1000000000) return false;

    uint16_t y;
    uint8_t m, d, hh, mm, ss;
    epoch_to_datetime(epoch, tz_hours, &y, &m, &d, &hh, &mm, &ss);
    return rtc_set_datetime(y, m, d, hh, mm, ss);
}

bool rtc_set_iso(const char *iso_str)
{
    if (iso_str == NULL || strlen(iso_str) < 19) return false;

    unsigned int y = 0, m = 0, d = 0, hh = 0, mm = 0, ss = 0;
    if (sscanf(iso_str, "%u-%u-%uT%u:%u:%u", &y, &m, &d, &hh, &mm, &ss) >= 6 ||
        sscanf(iso_str, "%u-%u-%ut%u:%u:%u", &y, &m, &d, &hh, &mm, &ss) >= 6 ||
        sscanf(iso_str, "%u-%u-%u %u:%u:%u", &y, &m, &d, &hh, &mm, &ss) >= 6 ||
        sscanf(iso_str, "%u/%u/%u %u:%u:%u", &y, &m, &d, &hh, &mm, &ss) >= 6) {
        return rtc_set_datetime((uint16_t)y, (uint8_t)m, (uint8_t)d,
                                (uint8_t)hh, (uint8_t)mm, (uint8_t)ss);
    }
    return false;
}
/* USER CODE END 1 */

