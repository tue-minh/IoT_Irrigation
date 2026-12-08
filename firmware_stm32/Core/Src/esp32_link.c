#include "esp32_link.h"
#include "main.h"
#include "ec600n.h"

/* Open-Drain active-LOW reset lines (PA6 & PA8):
 * GPIO_PIN_SET   = Hi-Z / floating (N-MOS off, no pull-up, NEVER drives 3.3V)
 * GPIO_PIN_RESET = pulled LOW to GND (active reset) */
#define OD_RELEASE_FLOAT    GPIO_PIN_SET
#define OD_PULL_LOW         GPIO_PIN_RESET

static volatile uint32_t s_last_cmd_ms = 0;
static volatile bool     s_ec600n_cmd_pending = false;

static bool     s_last_alert_pin = false;
static bool     s_esp32_reset_active = false;
static uint32_t s_esp32_reset_until_ms = 0;

static bool     s_ec600n_reset_active = false;
static uint32_t s_ec600n_reset_until_ms = 0;
static uint32_t s_ec600n_reset_count = 0;
static bool     s_ec600n_reinit_pending = false;

void esp32_link_init(void)
{
  HAL_GPIO_WritePin(PING_ESP32_GPIO_Port, PING_ESP32_Pin, GPIO_PIN_RESET);

  /* Safety-first: keep PA6 (ESP32_RESET) & PA8 (EC600N_RESET) strictly Open-Drain + No-Pull
   * and released (Hi-Z float) before/after init so 3.3V is NEVER driven onto ESP32 EN or EC600N 1.8V RESET_N. */
  HAL_GPIO_WritePin(ESP32_RESET_GPIO_Port, ESP32_RESET_Pin, OD_RELEASE_FLOAT);
  HAL_GPIO_WritePin(EC600N_RESET_GPIO_Port, EC600N_RESET_Pin, OD_RELEASE_FLOAT);
  {
    GPIO_InitTypeDef od_cfg = {0};
    od_cfg.Pin   = ESP32_RESET_Pin | EC600N_RESET_Pin;
    od_cfg.Mode  = GPIO_MODE_OUTPUT_OD;
    od_cfg.Pull  = GPIO_NOPULL;
    od_cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &od_cfg);
  }

  /* PA5 (ESP32_STATUS): rising-edge EXTI with pull-down to catch ESP32 HIGH pulse
   * even while blocking AT/I2C calls run in the main loop. */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin  = ESP32_STATUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(ESP32_STATUS_GPIO_Port, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  s_last_cmd_ms = HAL_GetTick();
  s_ec600n_cmd_pending = false;
  s_last_alert_pin = false;
  s_esp32_reset_active = false;
  s_ec600n_reset_active = false;
}

void esp32_link_trigger_esp32_reset(void)
{
  if (s_esp32_reset_active) {
    return;
  }
  HAL_GPIO_WritePin(ESP32_RESET_GPIO_Port, ESP32_RESET_Pin, OD_PULL_LOW);
  s_esp32_reset_active = true;
  s_esp32_reset_until_ms = HAL_GetTick() + ESP32_RESET_PULSE_MS;
}

void esp32_link_trigger_ec600n_reset(void)
{
  if (s_ec600n_reset_active) {
    return;
  }
  EC600N_ClearResetAlert();

  /* 1. Soft reset via UART (AT+CFUN=1,1) first */
  (void)EC600N_SoftReset();

  /* 2. Combined hard reset: pull PA8 Open-Drain LOW for 250ms, then release to Hi-Z float */
  HAL_GPIO_WritePin(EC600N_RESET_GPIO_Port, EC600N_RESET_Pin, OD_PULL_LOW);
  s_ec600n_reset_active = true;
  s_ec600n_reset_until_ms = HAL_GetTick() + EC600N_RESET_PULSE_MS;
  s_ec600n_reset_count++;
}

bool esp32_link_consume_ec600n_reset(void)
{
  if (!s_ec600n_reinit_pending) {
    return false;
  }
  s_ec600n_reinit_pending = false;
  return true;
}

void esp32_link_process(uint32_t now_ms)
{
  /* 1. Drive PA4 (PING_ESP32): HIGH continuously when EC600N needs reset, else LOW */
  bool need_alert = EC600N_NeedsResetAlert();
  if (need_alert != s_last_alert_pin) {
    s_last_alert_pin = need_alert;
    HAL_GPIO_WritePin(PING_ESP32_GPIO_Port, PING_ESP32_Pin,
                      need_alert ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }

  /* 2. Complete non-blocking Open-Drain reset pulses (release back to Hi-Z float) */
  if (s_esp32_reset_active && (int32_t)(now_ms - s_esp32_reset_until_ms) >= 0) {
    HAL_GPIO_WritePin(ESP32_RESET_GPIO_Port, ESP32_RESET_Pin, OD_RELEASE_FLOAT);
    s_esp32_reset_active = false;
    ec600n_log("[ESP32_LINK] PA6 reset pulse done (released to Hi-Z float)\r\n");
  }

  if (s_ec600n_reset_active && (int32_t)(now_ms - s_ec600n_reset_until_ms) >= 0) {
    HAL_GPIO_WritePin(EC600N_RESET_GPIO_Port, EC600N_RESET_Pin, OD_RELEASE_FLOAT);
    s_ec600n_reset_active = false;
    s_ec600n_reinit_pending = true;
    ec600n_log("[ESP32_LINK] PA8 EC600N hard-reset pulse done (released to Hi-Z float) -> re-init modem\r\n");
  }

  /* 3. Handle HIGH pulse command from ESP32 on PA5 -> soft + hard reset EC600N */
  if (s_ec600n_cmd_pending) {
    s_ec600n_cmd_pending = false;
    ec600n_log("[ESP32_LINK] PA5 HIGH from ESP32 -> resetting EC600N (soft AT+CFUN=1,1 + hard PA8 LOW)\r\n");
    esp32_link_trigger_ec600n_reset();
  }
}

uint32_t esp32_link_get_ec600n_reset_count(void) { return s_ec600n_reset_count; }

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != ESP32_STATUS_Pin) {
    return;
  }

  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - s_last_cmd_ms) < ESP32_CMD_COOLDOWN_MS) {
    return;
  }
  if (HAL_GPIO_ReadPin(ESP32_STATUS_GPIO_Port, ESP32_STATUS_Pin) == GPIO_PIN_SET) {
    s_last_cmd_ms = now;
    s_ec600n_cmd_pending = true;
  }
}
