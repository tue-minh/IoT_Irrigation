#ifndef __ESP32_LINK_H
#define __ESP32_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* Control pin timings (SAFETY: PA6 & PA8 are strictly Open-Drain + No-Pull,
 * NEVER driven push-pull HIGH; GPIO_PIN_SET = Hi-Z float, GPIO_PIN_RESET = LOW):
 *  - PA4 (PING_ESP32)   -> ESP32 GPIO25: HIGH = EC600N needs reset, LOW = normal
 *  - PA5 (ESP32_STATUS) <- ESP32 GPIO26: single HIGH pulse = reset EC600N (soft AT+CFUN=1,1 + hard PA8 LOW)
 *  - PA6 (ESP32_RESET)  -> ESP32 EN (Open-Drain, No-Pull: idle Hi-Z float, active LOW 80ms)
 *  - PA8 (EC600N_RESET) -> EC600N RESET_N (Open-Drain, No-Pull: idle Hi-Z float, active LOW 250ms)
 */
#define ESP32_CMD_COOLDOWN_MS         1000U   /* Min gap between PA5 reset triggers */
#define ESP32_RESET_PULSE_MS          80U     /* PA6 open-drain LOW pulse to ESP32 EN */
#define EC600N_RESET_PULSE_MS         250U    /* PA8 open-drain LOW pulse to EC600N RESET_N */

#define EC600N_RESET_ACTIVE_LOW       1

void     esp32_link_init(void);
void     esp32_link_process(uint32_t now_ms);
void     esp32_link_trigger_esp32_reset(void);
void     esp32_link_trigger_ec600n_reset(void);
bool     esp32_link_consume_ec600n_reset(void);
uint32_t esp32_link_get_ec600n_reset_count(void);

#ifdef __cplusplus
}
#endif

#endif /* __ESP32_LINK_H */
