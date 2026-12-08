/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "iwdg.h"
#include "rtc.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ec600n.h"
#include "irrigation_ctrl.h"
#include "aht30.h"
#include "console_cli.h"
#include "esp32_link.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ========================================================================== */
/* DEFAULT BOOT MODE CONFIGURATION                                            */
/* ========================================================================== */
#define DEFAULT_BOOT_MODE         SYS_MODE_NORMAL  /* Chế độ mặc định khi khởi động */

#define TELEMETRY_INTERVAL_MS     5000U   /* Chu kỳ gửi telemetry định kỳ (ms) */
#define MIN_TELEMETRY_INTERVAL_MS 1500U   /* Cooldown gộp các thay đổi trạng thái liên tiếp */
#define MQTT_MIN_PUB_GAP_MS       300U    /* Khoảng cách tối thiểu giữa 2 lệnh AT+QMTPUBEX */
#define MQTT_POST_RX_QUIET_MS     200U    /* Thời gian chờ yên tĩnh sau khi nhận URC +QMTRECV */
#define MAX_PENDING_EVENTS        6U
#define MAX_PENDING_RX_CMDS       6U
#define MAX_RX_CMD_JSON_LEN       256U
#define MAX_RX_CFG_JSON_LEN       1536U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
ec600n_device_t ec600n;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
typedef struct {
  char     json[320];
  uint16_t len;
} pending_event_t;

/* All large buffers kept in static .bss to prevent stack overflow */
static pending_event_t s_event_queue[MAX_PENDING_EVENTS];
static uint8_t         s_event_q_head = 0;
static uint8_t         s_event_q_tail = 0;

static char            s_rx_cmd_queue[MAX_PENDING_RX_CMDS][MAX_RX_CMD_JSON_LEN];
static uint8_t         s_rx_cmd_head = 0;
static uint8_t         s_rx_cmd_tail = 0;

static char            s_rx_cfg_buf[MAX_RX_CFG_JSON_LEN];
static volatile bool   s_rx_cfg_pending = false;

static char            s_telemetry_buf[1024];
static char            s_event_fmt_buf[320];

static volatile bool     s_telemetry_requested      = false;
static uint32_t          s_last_telemetry_sent_tick = 0;
static volatile uint32_t s_last_mqtt_rx_tick        = 0;

static float    s_cached_temp        = 29.4f;
static float    s_cached_rh          = 71.0f;
static float    s_cached_soil_pct[4] = { 42.5f, 44.0f, 46.2f, 48.1f };
static bool     s_soil_ch_ok[4]      = { true, true, true, true };
static bool     s_soil_fault_sent[4] = { false, false, false, false };
static bool     s_aht30_ok           = true;
static bool     s_aht30_fault_sent   = false;
static uint32_t s_relay_change_tick  = 0;

static bool enqueue_event(const char *json, uint16_t len)
{
  uint8_t next = (uint8_t)((s_event_q_head + 1U) % MAX_PENDING_EVENTS);
  if (next == s_event_q_tail) {
    /* Queue full: drop oldest event to keep room for latest state */
    s_event_q_tail = (uint8_t)((s_event_q_tail + 1U) % MAX_PENDING_EVENTS);
  }
  if (len >= sizeof(s_event_queue[0].json)) {
    len = (uint16_t)(sizeof(s_event_queue[0].json) - 1U);
  }
  memcpy(s_event_queue[s_event_q_head].json, json, len);
  s_event_queue[s_event_q_head].json[len] = '\0';
  s_event_queue[s_event_q_head].len = len;
  s_event_q_head = next;
  return true;
}

static bool dequeue_event(pending_event_t *out)
{
  if (s_event_q_head == s_event_q_tail) {
    return false;
  }
  *out = s_event_queue[s_event_q_tail];
  s_event_q_tail = (uint8_t)((s_event_q_tail + 1U) % MAX_PENDING_EVENTS);
  return true;
}

static void on_irrigation_event(const irrigation_event_info_t *ev)
{
  if (!ev || ev->type[0] == '\0') {
    return;
  }
  uint16_t ev_len = irrigation_build_event_json(s_event_fmt_buf, sizeof(s_event_fmt_buf), ev);
  if (ev_len > 0) {
    enqueue_event(s_event_fmt_buf, ev_len);
  }
  s_telemetry_requested = true;
}

static void emit_sensor_fault_once(uint8_t row, const char *reason)
{
  irrigation_event_info_t ev;
  memset(&ev, 0, sizeof(ev));
  strncpy(ev.type, "sensor_fault", sizeof(ev.type) - 1);
  ev.row = row;
  if (reason && reason[0] != '\0') {
    strncpy(ev.reason, reason, sizeof(ev.reason) - 1);
    ev.has_reason = true;
  }
  on_irrigation_event(&ev);
}

/* Sort helper for 16-sample array (Insertion sort) */
static void sort_u16(uint16_t *arr, uint8_t n)
{
  for (uint8_t i = 1; i < n; i++) {
    uint16_t key = arr[i];
    int j = i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
}

/* Helper to read analog moisture sensor from ADC1 with 16-sample trimmed average filter */
static uint16_t read_soil_moisture_filtered_raw(uint32_t channel)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.Channel = channel;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES; /* 480 cycles for high-impedance capacitive sensor settling */
  HAL_ADC_ConfigChannel(&hadc1, &sConfig);

  /* Allow internal ADC MUX to settle and perform 2 dummy reads to flush Sample & Hold capacitor */
  for (volatile int d = 0; d < 400; d++);
  for (uint8_t dummy = 0; dummy < 2; dummy++) {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    (void)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
  }

  #define ADC_SAMPLE_COUNT 16
  uint16_t samples[ADC_SAMPLE_COUNT];

  for (uint8_t i = 0; i < ADC_SAMPLE_COUNT; i++) {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    samples[i] = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    for (volatile int d = 0; d < 200; d++);
  }

  /* Sort samples in ascending order */
  sort_u16(samples, ADC_SAMPLE_COUNT);

  /* Trim 2 lowest & 2 highest outliers, average middle 12 */
  uint32_t sum = 0;
  for (uint8_t i = 2; i < ADC_SAMPLE_COUNT - 2; i++) {
    sum += samples[i];
  }
  return (uint16_t)(sum / (ADC_SAMPLE_COUNT - 4));
}

static uint8_t get_active_relay_mask(void)
{
  irrigation_state_t st = {0};
  irrigation_get_state(&st);
  return (uint8_t)((st.pump   ? 0x01U : 0x00U) |
                   (st.valve1 ? 0x02U : 0x00U) |
                   (st.valve2 ? 0x04U : 0x00U) |
                   (st.valve3 ? 0x08U : 0x00U));
}

/* Helper to read all 4 soil sensors, blank relay EMI transients, tare Vref/GND shift, and apply EMA */
static void read_all_soil_moisture_pct(float soil_pct[4])
{
  static float    s_ema_soil_pct[4]      = { -1.0f, -1.0f, -1.0f, -1.0f };
  static uint16_t s_baseline_raw[4]      = { 0, 0, 0, 0 };
  static uint16_t s_last_valid_raw[4]    = { 0, 0, 0, 0 };
  static int16_t  s_relay_adc_offset[4]  = { 0, 0, 0, 0 };
  static uint8_t  s_glitch_count[4]      = { 0, 0, 0, 0 };
  static uint8_t  s_prev_relay_mask      = 0xFFU;
  static bool     s_relay_offset_pending = false;
  static uint32_t s_last_adc_sample_tick = 0;

  uint32_t now       = HAL_GetTick();
  uint32_t hw_sw_t   = irrigation_get_last_relay_switch_tick();
  uint8_t  mask      = get_active_relay_mask();

  if (s_prev_relay_mask == 0xFFU) {
    s_prev_relay_mask = mask;
  } else if (mask != s_prev_relay_mask) {
    s_prev_relay_mask = mask;
    s_relay_change_tick = now;
    if (mask == 0U) {
      for (uint8_t i = 0; i < 4; i++) {
        s_relay_adc_offset[i] = 0;
      }
      s_relay_offset_pending = false;
    } else {
      s_relay_offset_pending = true;
    }
  }

  /* Hold previous clean reading during 500ms relay switching settling window */
  if (s_ema_soil_pct[0] >= 0.0f) {
    if ((now - s_relay_change_tick) < RELAY_SETTLE_BLANKING_MS ||
        (now - hw_sw_t) < RELAY_SETTLE_BLANKING_MS) {
      for (uint8_t i = 0; i < 4; i++) {
        soil_pct[i] = s_ema_soil_pct[i];
        s_cached_soil_pct[i] = s_ema_soil_pct[i];
      }
      return;
    }
    if (!s_relay_offset_pending && (now - s_last_adc_sample_tick) < 250U) {
      for (uint8_t i = 0; i < 4; i++) {
        soil_pct[i] = s_ema_soil_pct[i];
        s_cached_soil_pct[i] = s_ema_soil_pct[i];
      }
      return;
    }
  }

  s_last_adc_sample_tick = now;

  uint16_t raw[4];
  raw[0] = read_soil_moisture_filtered_raw(ADC_CHANNEL_0);
  raw[1] = read_soil_moisture_filtered_raw(ADC_CHANNEL_1);
  raw[2] = read_soil_moisture_filtered_raw(ADC_CHANNEL_2);
  raw[3] = read_soil_moisture_filtered_raw(ADC_CHANNEL_3);

  /* Tare relay GND/Vref shift against the clean all-relays-OFF baseline */
  if (s_relay_offset_pending) {
    for (uint8_t i = 0; i < 4; i++) {
      if (s_baseline_raw[i] > 0U && raw[i] >= 80U) {
        int32_t diff = (int32_t)raw[i] - (int32_t)s_baseline_raw[i];
        /* Clamp tare offset within realistic rail shift bounds (-400 .. +600 ADC counts) */
        if (diff > 600)  diff = 600;
        if (diff < -400) diff = -400;
        s_relay_adc_offset[i] = (int16_t)diff;
      }
    }
    s_relay_offset_pending = false;
  }

  for (uint8_t i = 0; i < 4; i++) {
    /* Hardware GND short guard (< 80 ADC); allow up to 4095 so dry resistive probes return to 0% */
    if (raw[i] < 80U) {
      if (s_glitch_count[i] < 20U) s_glitch_count[i]++;
      s_soil_ch_ok[i] = (s_glitch_count[i] < 10U);
      if (!s_soil_ch_ok[i] && !s_soil_fault_sent[i]) {
        s_soil_fault_sent[i] = true;
        static const char *k_soil_names[4] = { "S1 (B-1)", "S2 (B-3)", "S3 (C-1)", "S4 (C-3)" };
        char msg[88];
        snprintf(msg, sizeof(msg), "Cam bien dat %s loi ADC=%u (nghi chap GND)",
                 k_soil_names[i], (unsigned int)raw[i]);
        emit_sensor_fault_once((i < 2U) ? 2U : 3U, msg);
      }
      if (s_ema_soil_pct[i] >= 0.0f) {
        soil_pct[i] = s_ema_soil_pct[i];
        s_cached_soil_pct[i] = s_ema_soil_pct[i];
        continue;
      }
    }

    int32_t comp = (int32_t)raw[i] - (int32_t)s_relay_adc_offset[i];
    if (comp < 0) comp = 0;
    if (comp > 4095) comp = 4095;
    uint16_t raw_comp = (uint16_t)comp;

    /* Reject isolated single-sample EMI jump (>600 ADC counts) by holding EMA */
    if (s_last_valid_raw[i] > 0U && s_ema_soil_pct[i] > 2.0f) {
      int32_t step_diff = (int32_t)raw_comp - (int32_t)s_last_valid_raw[i];
      if ((step_diff > 600 || step_diff < -600) && s_glitch_count[i] < 3U) {
        s_glitch_count[i]++;
        soil_pct[i] = s_ema_soil_pct[i];
        s_cached_soil_pct[i] = s_ema_soil_pct[i];
        continue;
      }
    }

    s_glitch_count[i]    = 0;
    s_soil_ch_ok[i]      = true;
    s_soil_fault_sent[i] = false;
    s_last_valid_raw[i]  = raw_comp;

    /* Only update clean reference baseline when ALL relays are OFF */
    if (mask == 0U) {
      s_baseline_raw[i] = raw_comp;
    }

    float instant_pct = irrigation_calc_soil_pct(i, raw_comp);

    if (s_ema_soil_pct[i] < 0.0f) {
      s_ema_soil_pct[i] = instant_pct;
    } else {
      /* Exponential Moving Average: 30% new, 70% smoothed */
      s_ema_soil_pct[i] = (0.30f * instant_pct) + (0.70f * s_ema_soil_pct[i]);
    }
    soil_pct[i] = s_ema_soil_pct[i];
    s_cached_soil_pct[i] = s_ema_soil_pct[i];
  }

  irrigation_set_sensor_health(s_soil_ch_ok, s_aht30_ok);
}

/* Helper for debug mode: read both raw ADC and filtered % */
static void read_all_soil_sensors_debug(uint16_t raw_out[4], float pct_out[4])
{
  raw_out[0] = read_soil_moisture_filtered_raw(ADC_CHANNEL_0);
  raw_out[1] = read_soil_moisture_filtered_raw(ADC_CHANNEL_1);
  raw_out[2] = read_soil_moisture_filtered_raw(ADC_CHANNEL_2);
  raw_out[3] = read_soil_moisture_filtered_raw(ADC_CHANNEL_3);

  read_all_soil_moisture_pct(pct_out);
}

/* Send Telemetry packet using cached clean sensor readings and static buffer */
static bool send_telemetry_publish(void)
{
  if (!EC600N_IsMQTTConnected() || !EC600N_IsReady()) {
    return false;
  }

  int16_t rssi = EC600N_GetRssiDbm();

  uint16_t len = irrigation_build_telemetry_json(s_telemetry_buf,
                                                sizeof(s_telemetry_buf),
                                                s_cached_soil_pct,
                                                s_cached_temp,
                                                s_cached_rh,
                                                rssi);
  if (len > 0) {
    ec600n_log("[APP] Telemetry -> '%s' (%u bytes):\r\n%s\r\n",
               EC600N_TOPIC_DATA, len, s_telemetry_buf);
    return EC600N_PublishEx(EC600N_TOPIC_DATA, (const uint8_t *)s_telemetry_buf, len, 1, 0);
  }
  return false;
}

/* Publish telemetry while preserving concurrent /command or /config requests and updating rate-limit ticks */
static bool dispatch_telemetry_publish(uint32_t *last_telemetry_tick,
                                       uint32_t *last_mqtt_pub_tick)
{
  bool had_req = s_telemetry_requested;
  s_telemetry_requested = false;
  bool ok = send_telemetry_publish();
  if (!ok && had_req) {
    s_telemetry_requested = true;
  }

  uint32_t pub_done = HAL_GetTick();
  *last_telemetry_tick = pub_done;
  s_last_telemetry_sent_tick = pub_done;
  *last_mqtt_pub_tick = (pub_done != 0U) ? pub_done : 1U;
  return ok;
}

/* Multi-Topic MQTT incoming message router (Queues payloads without stack bloat or re-entrant AT calls) */
static void on_mqtt_message_received(const char *topic, const uint8_t *payload, uint16_t len)
{
  if (topic == NULL || payload == NULL || len == 0) return;
  s_last_mqtt_rx_tick = HAL_GetTick();

  ec600n_log("[APP] MQTT Recv on topic '%s' (%u bytes)\r\n", topic, (unsigned int)len);

  /* ROUTE 1: Topic /command */
  if (strstr(topic, "/command") != NULL || strstr(topic, "command") != NULL) {
    if (len >= MAX_RX_CMD_JSON_LEN) {
      ec600n_log("[APP] Command payload too large (%u >= %u), dropped\r\n",
                 (unsigned int)len, (unsigned int)MAX_RX_CMD_JSON_LEN);
      return;
    }
    uint8_t next = (uint8_t)((s_rx_cmd_head + 1U) % MAX_PENDING_RX_CMDS);
    if (next == s_rx_cmd_tail) {
      s_rx_cmd_tail = (uint8_t)((s_rx_cmd_tail + 1U) % MAX_PENDING_RX_CMDS);
    }
    memcpy(s_rx_cmd_queue[s_rx_cmd_head], payload, len);
    s_rx_cmd_queue[s_rx_cmd_head][len] = '\0';
    s_rx_cmd_head = next;
  }
  /* ROUTE 2: Topic /config */
  else if (strstr(topic, "/config") != NULL || strstr(topic, "config") != NULL) {
    if (len >= sizeof(s_rx_cfg_buf)) {
      ec600n_log("[APP] Config payload too large (%u >= %u), dropped\r\n",
                 (unsigned int)len, (unsigned int)sizeof(s_rx_cfg_buf));
      return;
    }
    memcpy(s_rx_cfg_buf, payload, len);
    s_rx_cfg_buf[len] = '\0';
    s_rx_cfg_pending = true;
  }
}

/* Dequeues and processes /config and /command in main loop context after flushing physics */
static void process_pending_mqtt_downlink(uint32_t *last_physics_tick)
{
  if (!s_rx_cfg_pending && (s_rx_cmd_head == s_rx_cmd_tail)) {
    return;
  }

  /* Flush water/time integration with old state/rates up to exact instant before applying changes */
  uint32_t now = HAL_GetTick();
  uint32_t dt = now - *last_physics_tick;
  if (dt > 0U) {
    *last_physics_tick = now;
    irrigation_step_physics(dt, s_cached_soil_pct, s_cached_temp, s_cached_rh);
  }

  if (s_rx_cfg_pending) {
    s_rx_cfg_pending = false;
    bool ok = irrigation_handle_config(s_rx_cfg_buf);
    if (!ok) {
      irrigation_event_info_t rej_ev;
      memset(&rej_ev, 0, sizeof(rej_ev));
      strncpy(rej_ev.type, "config_rejected", sizeof(rej_ev.type) - 1);
      rej_ev.row = 0;
      strncpy(rej_ev.reason, "Cau hinh khong hop le, giu ban hop le cu", sizeof(rej_ev.reason) - 1);
      rej_ev.has_reason = true;
      on_irrigation_event(&rej_ev);
    }
    s_telemetry_requested = true;
  }

  while (s_rx_cmd_head != s_rx_cmd_tail) {
    const char *cmd_str = s_rx_cmd_queue[s_rx_cmd_tail];
    irrigation_event_info_t ev;
    memset(&ev, 0, sizeof(ev));

    bool handled = irrigation_handle_command(cmd_str, &ev);
    s_rx_cmd_tail = (uint8_t)((s_rx_cmd_tail + 1U) % MAX_PENDING_RX_CMDS);

    if (ev.type[0] != '\0') {
      on_irrigation_event(&ev);
    }
    if (handled) {
      s_telemetry_requested = true;
    }
  }
}

static void on_sms_received(uint8_t index)
{
  ec600n_log("[APP] New SMS received at index %d\r\n", index);
  ec600n_sms_t sms;
  if (ec600n_sms_read(&g_ec600n_dev, index, &sms) == EC600N_OK) {
    ec600n_log("[APP] SMS content: %s\r\n", sms.text);
    irrigation_process_rest_payload(sms.text, NULL, 0);
    ec600n_sms_delete(&g_ec600n_dev, index);
  }
}

/**
 * @brief  Initializes the Quectel EC600N 4G LTE modem and subscriptions.
 */
void ec600n_system_init(void)
{
  /* 1. Khởi tạo modem và bộ thư viện MQTT trước */
  EC600N_Init();

  /* 2. Đăng ký các Callback SAU KHI INIT để không bị memset xóa mất */
  EC600N_SetMQTTRecvCallback(on_mqtt_message_received);
  ec600n_set_sms_recv_cb(&g_ec600n_dev, on_sms_received);

  /* 3. Đăng ký các topic cần Subscribe chuẩn theo backend: /command và /config */
  EC600N_Subscribe(EC600N_TOPIC_COMMAND, 1);
  EC600N_Subscribe(EC600N_TOPIC_CONFIG, 1);
}

/* Override weak watchdog hook inside EC600N AT/MQTT wait loops */
void ec600n_watchdog_kick(void)
{
  HAL_IWDG_Refresh(&hiwdg);
}

void blink(void)
{
  HAL_IWDG_Refresh(&hiwdg);
  HAL_GPIO_WritePin(LED_MCU_GPIO_Port, LED_MCU_Pin, GPIO_PIN_RESET);
  for (uint32_t i = 0; i < 5; i++)
  {
      HAL_IWDG_Refresh(&hiwdg);
      esp32_link_process(HAL_GetTick());
      HAL_GPIO_TogglePin(LED_MCU_GPIO_Port, LED_MCU_Pin);
      HAL_Delay(200);
  }
  HAL_GPIO_WritePin(LED_MCU_GPIO_Port, LED_MCU_Pin, GPIO_PIN_SET);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* Check if DFU Bootloader was requested via CLI command */
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  PWR->CR |= PWR_CR_DBP;
  if (RTC->BKP0R == DFU_BOOT_MAGIC_WORD || DFU_RAM_FLAG == DFU_BOOT_MAGIC_WORD) {
    RTC->BKP0R = 0;
    DFU_RAM_FLAG = 0;
    PWR->CR &= ~PWR_CR_DBP;

    /* Remap System Memory (0x1FFF0000) to 0x00000000 */
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    SYSCFG->MEMRMP = 0x01;

    /* Jump to ST System Memory Bootloader (USB DFU) */
    uint32_t boot_addr = 0x1FFF0000;
    __set_MSP(*(volatile uint32_t *)boot_addr);
    void (*SysMemBootJump)(void) = (void (*)(void)) (*(volatile uint32_t *)(boot_addr + 4));
    SysMemBootJump();
    while (1);
  }
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  MX_USART1_UART_Init();
  MX_RTC_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */

  /* Initialize ESP32 <-> STM32 heartbeat right away (runs during 15s boot blink) */
  esp32_link_init();

  /* Initialize AHT30 Temperature & Humidity sensor on I2C1 (PB6=SCL, PB7=SDA) */
  bool aht30_detected = aht30_init(&hi2c1);
  if (aht30_detected) {
    float t_init = 0.0f, h_init = 0.0f;
    if (aht30_read(&hi2c1, &t_init, &h_init)) {
      s_cached_temp = t_init;
      s_cached_rh   = h_init;
      s_aht30_ok    = true;
    }
  }

  blink();

  /* Initialize Irrigation Actuators, Flash Config & Safety Interlocks */
  irrigation_init();
  irrigation_set_event_callback(on_irrigation_event);

  /* Prime soil moisture baseline while all relays are guaranteed OFF */
  {
    float init_soil[4];
    read_all_soil_moisture_pct(init_soil);
  }

  /* Initialize Console CLI with default boot mode */
  console_cli_init(DEFAULT_BOOT_MODE);

  ec600n_log("\r\n====================================================================\r\n");
  ec600n_log("   STM32F401 + EC600N 4G LTE IoT SMART IRRIGATION SYSTEM          \r\n");
  ec600n_log("--------------------------------------------------------------------\r\n");
  ec600n_log(" * Initial Mode : %s\r\n", console_get_mode_name(g_current_mode));
  ec600n_log(" * AHT30 Sensor : %s\r\n", aht30_detected ? "DETECTED & READY" : "NOT DETECTED");
  ec600n_log(" * USB CLI Active: Type 'help' for command list                     \r\n");
  ec600n_log("   - 'debug'    : Switch to Sensor Debug Test mode (pause 4G)       \r\n");
  ec600n_log("   - 'normal'   : Switch to Normal Production mode (4G LTE MQTT)    \r\n");
  ec600n_log("   - 'dfu'      : Reboot into STM32 USB DFU Bootloader for flashing \r\n");
  ec600n_log("   - 'status'   : View detailed system & sensor status              \r\n");
  ec600n_log("====================================================================\r\n\r\n");

  static bool s_ec600n_initialized = false;
  if (g_current_mode == SYS_MODE_NORMAL) {
    ec600n_system_init();
    s_ec600n_initialized = true;
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_heartbeat = 0;
  uint32_t last_sensor_log_tick = 0;
  uint32_t last_telemetry_tick = 0;
  uint32_t last_physics_tick = HAL_GetTick();
  bool     initial_telemetry_sent = false;

  while (1)
  {
    /* 0. Refresh Independent Watchdog (IWDG ~32.7s timeout) */
    HAL_IWDG_Refresh(&hiwdg);

    /* 1. Process USB CLI input commands (works in BOTH modes!) */
    console_cli_process();

    uint32_t now = HAL_GetTick();

    /* 1b. Service ESP32 heartbeat ping, PA5 decoder & watchdog (works in BOTH modes!) */
    esp32_link_process(now);

    /* 2. Execute active mode logic */
    if (g_current_mode == SYS_MODE_DEBUG)
    {
      /* ------------------------------------------------------------------ */
      /* SENSOR DEBUG TEST MODE                                             */
      /* ------------------------------------------------------------------ */
      if (now - last_sensor_log_tick >= 200) {
        last_sensor_log_tick = now;

        /* 1. Read 4 capacitive soil moisture sensors (Raw ADC + Filtered %) */
        uint16_t raw_soil[4] = {0};
        float    pct_soil[4] = {0.0f};
        read_all_soil_sensors_debug(raw_soil, pct_soil);

        /* 2. Read AHT30 temperature, humidity, and calculate VPD */
        float temp_c = s_cached_temp;
        float rh_pct = s_cached_rh;
        bool aht_read_ok = aht30_read(&hi2c1, &temp_c, &rh_pct);
        if (aht_read_ok) {
          s_cached_temp = temp_c;
          s_cached_rh   = rh_pct;
          s_aht30_ok    = true;
        }
        float vpd_kpa = irrigation_calc_vpd(s_cached_temp, s_cached_rh);

        /* 3. Output formatted data via USB CDC */
        ec600n_log("[SOIL SENSORS] CH0(PA0): %4u (%5.1f%%) | CH1(PA1): %4u (%5.1f%%) | CH2(PA2): %4u (%5.1f%%) | CH3(PA3): %4u (%5.1f%%)\r\n",
                   raw_soil[0], pct_soil[0],
                   raw_soil[1], pct_soil[1],
                   raw_soil[2], pct_soil[2],
                   raw_soil[3], pct_soil[3]);

        if (aht_read_ok) {
          ec600n_log("[AHT30 I2C1  ] Temp: %5.1f *C | RH: %5.1f %% | VPD: %5.2f kPa | Status: OK\r\n",
                     s_cached_temp, s_cached_rh, vpd_kpa);
        } else {
          ec600n_log("[AHT30 I2C1  ] Status: DISCONNECTED or I2C READ TIMEOUT (holding %.1f *C / %.1f %%)\r\n",
                     s_cached_temp, s_cached_rh);
        }

        char rtc_now_str[40];
        rtc_get_iso_str(rtc_now_str, sizeof(rtc_now_str));
        ec600n_log("[RTC CLOCK   ] Time: %s | Epoch: %lu | Synced: %s\r\n",
                   rtc_now_str, (unsigned long)rtc_get_epoch(),
                   rtc_is_synced() ? "YES (Cloud Synced)" : "NO (Default/Running)");
        ec600n_log("--------------------------------------------------------------------------------\r\n");

        HAL_GPIO_TogglePin(LED_MCU_GPIO_Port, LED_MCU_Pin);
      }
    }
    else
    {
      /* ------------------------------------------------------------------ */
      /* NORMAL / PRODUCTION MODE (EC600N 4G LTE + MQTT)                    */
      /* ------------------------------------------------------------------ */
      HAL_GPIO_WritePin(LED_MCU_GPIO_Port, LED_MCU_Pin, GPIO_PIN_RESET);
      if (esp32_link_consume_ec600n_reset()) {
        s_ec600n_initialized = false;
        initial_telemetry_sent = false;
      }
      if (!s_ec600n_initialized) {
        ec600n_log("[APP] Initializing EC600N 4G LTE Modem...\r\n");
        ec600n_system_init();
        s_ec600n_initialized = true;
        last_physics_tick = HAL_GetTick();
      }

      /* Service EC600N state machine, DMA reception, and URC dispatcher */
      EC600N_Process();

      /* Execute any queued /config or /command outside AT parser context */
      process_pending_mqtt_downlink(&last_physics_tick);

      now = HAL_GetTick();
      uint32_t hw_relay_sw_tick = irrigation_get_last_relay_switch_tick();

      /* Non-blocking 2-phase AHT30 read every 1s (trigger -> wait 80ms -> fetch; skip during 500ms relay transient) */
      static uint32_t s_last_aht30_read = 0;
      static uint32_t s_aht30_trig_tick = 0;
      static bool     s_aht30_meas_busy = false;
      static uint8_t  s_aht30_fail_streak = 0;
      bool relay_quiet = (now - s_relay_change_tick >= RELAY_SETTLE_BLANKING_MS) &&
                         (now - hw_relay_sw_tick >= RELAY_SETTLE_BLANKING_MS);

      if (!s_aht30_meas_busy) {
        if ((now - s_last_aht30_read >= 1000U) && relay_quiet) {
          s_last_aht30_read = now;
          if (aht30_trigger(&hi2c1)) {
            s_aht30_trig_tick = now;
            s_aht30_meas_busy = true;
          } else {
            if (s_aht30_fail_streak < 10U) s_aht30_fail_streak++;
          }
        }
      } else if ((now - s_aht30_trig_tick >= 85U) && relay_quiet) {
        s_aht30_meas_busy = false;
        float t = 0.0f, h = 0.0f;
        if (aht30_fetch(&hi2c1, &t, &h) && t > -20.0f && t < 85.0f && h >= 0.0f && h <= 100.0f) {
          s_cached_temp       = t;
          s_cached_rh         = h;
          s_aht30_fail_streak = 0;
          s_aht30_ok          = true;
          s_aht30_fault_sent  = false;
        } else {
          if (s_aht30_fail_streak < 10U) s_aht30_fail_streak++;
        }
      }

      if (s_aht30_fail_streak >= 5U) {
        s_aht30_ok = false;
        if (!s_aht30_fault_sent) {
          s_aht30_fault_sent = true;
          emit_sensor_fault_once(0, "Cam bien AHT30 (I2C1) mat ket noi hoac loi CRC");
        }
        /* Recover I2C1 peripheral if bus locked by EMI */
        (void)HAL_I2C_DeInit(&hi2c1);
        MX_I2C1_Init();
        (void)aht30_init(&hi2c1);
        s_aht30_fail_streak = 0;
      }
      irrigation_set_sensor_health(s_soil_ch_ok, s_aht30_ok);

      /* Step physics (flow integration and round-robin AUTO evaluation) every 100ms */
      now = HAL_GetTick();
      uint32_t delta_physics = now - last_physics_tick;
      if (delta_physics >= 100U) {
        last_physics_tick = now;
        float current_soil_pct[4];
        read_all_soil_moisture_pct(current_soil_pct);
        irrigation_step_physics(delta_physics, current_soil_pct, s_cached_temp, s_cached_rh);
      }

      static uint32_t s_last_mqtt_pub_tick = 0;

      /* Outbound MQTT serialized publisher (with post-RX quiet window & publish spacing) */
      if (EC600N_IsMQTTConnected() && EC600N_IsReady()) {
        static uint32_t s_last_network_sync_tick = 0;

        /* Periodic RTC clock sync from 4G network every 1 hour */
        if (s_last_network_sync_tick == 0U || (now - s_last_network_sync_tick >= 3600000UL)) {
          s_last_network_sync_tick = now;
          ec600n_time_t nitz_time;
          if (ec600n_get_time(&g_ec600n_dev, &nitz_time) == EC600N_OK && nitz_time.year >= 2024) {
            irrigation_sync_time_from_ec600n(&nitz_time);
          }
        }

        now = HAL_GetTick();
        bool rx_quiet_ok = (now - s_last_mqtt_rx_tick >= MQTT_POST_RX_QUIET_MS);

        if (!initial_telemetry_sent) {
          if (rx_quiet_ok && (s_last_mqtt_pub_tick == 0U || (now - s_last_mqtt_pub_tick >= MIN_TELEMETRY_INTERVAL_MS))) {
            ec600n_log("[APP] MQTT Connected! Sending initial telemetry...\r\n");
            if (dispatch_telemetry_publish(&last_telemetry_tick, &s_last_mqtt_pub_tick)) {
              initial_telemetry_sent = true;
            }
          }
        } else if (rx_quiet_ok && (now - s_last_mqtt_pub_tick >= MQTT_MIN_PUB_GAP_MS)) {
          /* Priority 1: Dispatch any pending command/actuator events (spaced by >=300ms) */
          pending_event_t ev;
          if (dequeue_event(&ev)) {
            ec600n_log("[APP] Dispatching Event -> '%s': %s\r\n", EC600N_TOPIC_EVENTS, ev.json);
            EC600N_PublishEx(EC600N_TOPIC_EVENTS, (const uint8_t *)ev.json, ev.len, 1, 0);
            s_last_mqtt_pub_tick = HAL_GetTick();
          }
          /* Priority 2: State-change telemetry requested by downlink command (rate-limited) */
          else if (s_telemetry_requested && (now - s_last_telemetry_sent_tick >= MIN_TELEMETRY_INTERVAL_MS)) {
            ec600n_log("[APP] Dispatching State Change Telemetry...\r\n");
            dispatch_telemetry_publish(&last_telemetry_tick, &s_last_mqtt_pub_tick);
          }
          /* Priority 3: Periodic sensor telemetry */
          else if (now - last_telemetry_tick >= TELEMETRY_INTERVAL_MS) {
            dispatch_telemetry_publish(&last_telemetry_tick, &s_last_mqtt_pub_tick);
          }
        }
      } else {
        initial_telemetry_sent = false;
        s_last_mqtt_pub_tick = 0;
      }

      /* Heartbeat LED blink every 1 second */
      if (now - last_heartbeat >= 1000U) {
        last_heartbeat = now;
        HAL_GPIO_TogglePin(LED_MCU_GPIO_Port, LED_MCU_Pin);
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE
                              |RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
