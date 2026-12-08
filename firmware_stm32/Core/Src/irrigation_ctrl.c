/**
  ******************************************************************************
  * @file    irrigation_ctrl.c
  * @brief   Implementation of Irrigation Actuator Controller, Round-Robin AUTO
  *          Scheduler (A -> B -> C -> A), 12-Nozzle Flow Calibration, Flash
  *          Journal Persistence, Safety Interlock, and MQTT JSON Parser/Builder.
  ******************************************************************************
  */

#include "irrigation_ctrl.h"
#include "rtc.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include <errno.h>

/* -------------------------------------------------------------------------- */
/* Flash Persistence Constants (STM32F401CCU6 Sector 5: 0x08020000, 128 KB)   */
/* -------------------------------------------------------------------------- */
#ifndef IRRIGATION_FLASH_BASE_ADDR
#define IRRIGATION_FLASH_BASE_ADDR      0x08020000UL
#endif
#define IRRIGATION_FLASH_SECTOR_SIZE    (128UL * 1024UL)
#define IRRIGATION_FLASH_RECORD_SIZE    256UL
#define IRRIGATION_FLASH_SLOT_COUNT     (IRRIGATION_FLASH_SECTOR_SIZE / IRRIGATION_FLASH_RECORD_SIZE)
#define IRRIGATION_FLASH_HEADER_MAGIC   0x49524346UL /* "IRCF" */
#define IRRIGATION_FLASH_COMMIT_MAGIC   0x434F4D54UL /* "COMT" */
#define IRRIGATION_FLASH_FORMAT_VER     2U

typedef struct __attribute__((aligned(4))) {
    uint32_t            header_magic;
    uint16_t            format_version;
    uint16_t            payload_size;
    uint32_t            config_version;
    uint32_t            sequence;
    irrigation_config_t cfg;
    uint8_t             reserved[IRRIGATION_FLASH_RECORD_SIZE - 24U - sizeof(irrigation_config_t)];
    uint32_t            crc32;
    uint32_t            commit_magic;
} irrigation_flash_record_t;

/* Compile-time size assertion for 256-byte Flash journal slot */
typedef char assert_flash_record_size[(sizeof(irrigation_flash_record_t) == IRRIGATION_FLASH_RECORD_SIZE) ? 1 : -1];

/* -------------------------------------------------------------------------- */
/* Static System State & Default Configuration (No Demo Water Pre-fill)       */
/* -------------------------------------------------------------------------- */
static irrigation_system_state_t s_system = {
    .device_id    = EC600N_DEVICE_ID,
    .seq          = 0,
    .pump         = false,
    .tank_ok      = true,
    .control_mode = "auto",
    .rssi_dbm     = -67,
    .rows = {
        { .id = 1, .valve = false, .daily_l = 0.0f, .flow_lpm = 0.0f, .mode = ROW_MODE_IDLE, .pending = false, .cycle_l = 0.0f, .active_sec = 0 },
        { .id = 2, .valve = false, .daily_l = 0.0f, .flow_lpm = 0.0f, .mode = ROW_MODE_IDLE, .pending = false, .cycle_l = 0.0f, .active_sec = 0 },
        { .id = 3, .valve = false, .daily_l = 0.0f, .flow_lpm = 0.0f, .mode = ROW_MODE_IDLE, .pending = false, .cycle_l = 0.0f, .active_sec = 0 }
    }
};

static irrigation_config_t s_config = {
    .scheduleCount     = 4,
    .scheduleHour      = { 6, 10, 14, 18 },
    .scheduleMinute    = { 0, 0, 0, 0 },
    .row1Mode          = "volume",
    .row1DurationSec   = 45,
    .targetL           = { 0.15f, 0.15f, 0.15f },
    .maxSeconds        = { 900, 900, 900 },
    .low               = { 70.0f, 70.0f },
    .high              = { 85.0f, 85.0f },
    .soakSeconds       = { 1800, 1800 },
    .vpdHot            = 1.2f,
    .vpdThresholdBoost = 8.0f,
    .vpdVolumeBoost    = 0.35f,
    .soilDry           = { 3100, 3100, 3100, 3100 },
    .soilWet           = { 1250, 1250, 1250, 1250 },
    .floatLowLevel     = true,
    .flowCalPulsesPerL = { 450, 450, 450 },
    .noFlowDelaySec    = 5,
    .autoSliceSeconds  = AUTO_SLICE_DEFAULT_SEC,
    .potDripRateLph    = {
        { 3.6f, 3.6f, 3.6f, 3.6f },
        { 3.6f, 3.6f, 3.6f, 3.6f },
        { 4.2f, 4.2f, 4.2f, 4.2f }
    },
    .dripCalibrated    = true,
    .configVersion     = 1
};

/* Static staging buffer for atomic /config validation (kept off stack) */
static irrigation_config_t       s_staging_cfg;
static irrigation_flash_record_t s_flash_record_buf;
static bool                      s_config_saved_in_flash = false;
static bool                      s_flash_save_deferred   = false;
static uint32_t                  s_flash_last_seq        = 0;

/* High-precision 64-bit accumulators to avoid float drift across small steps */
static double s_pot_daily_l[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW];
static double s_pot_cycle_l[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW];
static double s_row_daily_l[IRRIGATION_ROW_COUNT];
static double s_job_cycle_l[IRRIGATION_ROW_COUNT];

/* Round-robin AUTO scheduler & per-row job states */
static row_job_t        s_jobs[IRRIGATION_ROW_COUNT];
static auto_scheduler_t s_sched = {
    .active_row       = -1,
    .target_row       = -1,
    .next_row         = 0,
    .slice_active_ms  = 0,
    .slice_limit_ms   = AUTO_SLICE_DEFAULT_SEC * 1000UL,
    .phase            = SCHED_PHASE_IDLE,
    .phase_elapsed_ms = 0
};
static uint32_t s_next_job_id = 0;

/* Row 1 schedule deduplication tracking */
static int s_row1_last_trig_year = -1;
static int s_row1_last_trig_mon  = -1;
static int s_row1_last_trig_date = -1;
static int s_row1_last_trig_hour = -1;
static int s_row1_last_trig_min  = -1;

/* Row B & C moisture confirmation timers (ms) */
static uint32_t s_low_confirm_ms[IRRIGATION_ROW_COUNT]  = { 0, 0, 0 };
static uint32_t s_high_confirm_ms[IRRIGATION_ROW_COUNT] = { 0, 0, 0 };

/* Sensor health & RTC day rollover tracking */
static bool     s_soil_sensor_ok[IRRIGATION_SOIL_SENSOR_COUNT] = { true, true, true, true };
static bool     s_env_sensor_ok   = true;
static bool     s_last_rtc_valid  = false;
static uint8_t  s_last_rtc_year   = 0;
static uint8_t  s_last_rtc_month  = 0;
static uint8_t  s_last_rtc_date   = 0;
static uint32_t s_last_relay_tick = 0;
static bool     s_uncalib_reported[IRRIGATION_ROW_COUNT] = { false, false, false };

/* Event notification callback */
static irrigation_event_cb_t s_event_callback = NULL;

/* Forward declarations */
static void emit_event(const char *type, uint8_t row, bool has_liters, float liters, const char *reason);
static void set_valve_hw(uint8_t row, bool open);
static void set_pump_hw(bool on);
static void refresh_row_state_Mirror(void);
static void update_rtc_day_baseline(void);

void irrigation_set_event_callback(irrigation_event_cb_t cb)
{
    s_event_callback = cb;
}

uint32_t irrigation_get_last_relay_switch_tick(void)
{
    return s_last_relay_tick;
}

static void emit_event(const char *type, uint8_t row, bool has_liters, float liters, const char *reason)
{
    if (!s_event_callback || !type || type[0] == '\0') return;
    irrigation_event_info_t ev;
    memset(&ev, 0, sizeof(ev));
    strncpy(ev.type, type, sizeof(ev.type) - 1);
    ev.row = row;
    ev.has_liters = has_liters;
    ev.liters = liters;
    if (reason && reason[0] != '\0') {
        strncpy(ev.reason, reason, sizeof(ev.reason) - 1);
        ev.has_reason = true;
    }
    s_event_callback(&ev);
}

/* -------------------------------------------------------------------------- */
/* Mode string helper                                                         */
/* -------------------------------------------------------------------------- */
static const char* row_mode_to_string(irrigation_row_mode_t m)
{
    switch (m) {
        case ROW_MODE_MANUAL:       return "manual";
        case ROW_MODE_AUTO:         return "auto";
        case ROW_MODE_SOAKING:      return "soaking";
        case ROW_MODE_FAULT_LOCKED: return "fault_locked";
        case ROW_MODE_IDLE:
        default:                    return "idle";
    }
}

/* -------------------------------------------------------------------------- */
/* Calibration & Flow Rate Calculation Helpers (Section 7 & 8)                */
/* -------------------------------------------------------------------------- */
bool irrigation_is_row_calibrated(uint8_t row)
{
    if (row < 1 || row > IRRIGATION_ROW_COUNT) return false;
    if (!s_config.dripCalibrated) return false;
    uint8_t r = row - 1;
    for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
        float rate = s_config.potDripRateLph[r][j];
        if (!isfinite(rate) || rate < POT_DRIP_MIN_LPH || rate > POT_DRIP_MAX_LPH) {
            return false;
        }
    }
    return true;
}

void irrigation_set_calibrated(bool calibrated)
{
    s_config.dripCalibrated = calibrated;
    for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
        s_uncalib_reported[i] = false;
        if (s_system.pump && s_system.rows[i].valve) {
            s_system.rows[i].flow_lpm = irrigation_get_row_calibrated_flow_lpm(i + 1);
        } else {
            s_system.rows[i].flow_lpm = 0.0f;
        }
    }
}

float irrigation_get_row_calibrated_flow_lpm(uint8_t row)
{
    if (!irrigation_is_row_calibrated(row)) return 0.0f;
    uint8_t r = row - 1;
    double sum_lph = 0.0;
    for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
        sum_lph += (double)s_config.potDripRateLph[r][j];
    }
    return (float)(sum_lph / 60.0);
}

void irrigation_get_scheduler_state(auto_scheduler_t *sched_out, row_job_t jobs_out[IRRIGATION_ROW_COUNT])
{
    if (sched_out != NULL) {
        *sched_out = s_sched;
    }
    if (jobs_out != NULL) {
        for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
            jobs_out[i] = s_jobs[i];
        }
    }
}

void irrigation_get_pot_daily_liters(float pot_l_out[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW])
{
    if (pot_l_out == NULL) return;
    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
            pot_l_out[r][j] = (float)s_pot_daily_l[r][j];
        }
    }
}

void irrigation_get_pot_cycle_liters(float pot_l_out[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW])
{
    if (pot_l_out == NULL) return;
    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
            pot_l_out[r][j] = (float)s_pot_cycle_l[r][j];
        }
    }
}

bool irrigation_is_config_saved(void)
{
    return s_config_saved_in_flash;
}

uint32_t irrigation_get_config_version(void)
{
    return s_config.configVersion;
}

void irrigation_set_sensor_health(const bool soil_ok[IRRIGATION_SOIL_SENSOR_COUNT], bool env_ok)
{
    if (soil_ok != NULL) {
        for (uint8_t i = 0; i < IRRIGATION_SOIL_SENSOR_COUNT; i++) {
            s_soil_sensor_ok[i] = soil_ok[i];
        }
    }
    s_env_sensor_ok = env_ok;
}

void irrigation_reset_daily_water(uint8_t row)
{
    if (row >= 1 && row <= IRRIGATION_ROW_COUNT) {
        uint8_t r = row - 1;
        s_row_daily_l[r] = 0.0;
        s_system.rows[r].daily_l = 0.0f;
        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
            s_pot_daily_l[r][j] = 0.0;
        }
    } else {
        for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
            s_row_daily_l[r] = 0.0;
            s_system.rows[r].daily_l = 0.0f;
            for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
                s_pot_daily_l[r][j] = 0.0;
            }
        }
    }
}

static void refresh_row_state_Mirror(void)
{
    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        s_system.rows[r].daily_l    = (float)s_row_daily_l[r];
        s_system.rows[r].pending    = s_jobs[r].pending;
        s_system.rows[r].cycle_l    = (float)s_job_cycle_l[r];
        s_system.rows[r].active_sec = (uint32_t)(s_jobs[r].active_ms / 1000ULL);
        if (s_system.pump && s_system.rows[r].valve) {
            s_system.rows[r].flow_lpm = irrigation_get_row_calibrated_flow_lpm(r + 1);
        } else {
            s_system.rows[r].flow_lpm = 0.0f;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Flash Persistence Engine (CRC32 + Journal in Sector 5)                     */
/* -------------------------------------------------------------------------- */
static uint32_t calc_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 1UL) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

static bool validate_config_struct(const irrigation_config_t *cfg)
{
    if (cfg == NULL) return false;
    if (cfg->scheduleCount < 1 || cfg->scheduleCount > IRRIGATION_MAX_SCHEDULE_SLOTS) return false;
    for (uint8_t i = 0; i < cfg->scheduleCount; i++) {
        if (cfg->scheduleHour[i] > 23 || cfg->scheduleMinute[i] > 59) return false;
    }
    if (strcmp(cfg->row1Mode, "volume") != 0 && strcmp(cfg->row1Mode, "duration") != 0) return false;
    if (cfg->row1DurationSec < 1) return false;
    if (cfg->autoSliceSeconds < AUTO_SLICE_MIN_SEC || cfg->autoSliceSeconds > AUTO_SLICE_MAX_SEC) return false;

    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        if (!isfinite(cfg->targetL[r]) || cfg->targetL[r] <= 0.0f || cfg->targetL[r] > 1000.0f) return false;
        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
            float rate = cfg->potDripRateLph[r][j];
            if (!isfinite(rate) || rate < POT_DRIP_MIN_LPH || rate > POT_DRIP_MAX_LPH) return false;
        }
    }
    for (uint8_t i = 0; i < 2; i++) {
        if (!isfinite(cfg->low[i]) || !isfinite(cfg->high[i])) return false;
        if (cfg->low[i] < 0.0f || cfg->high[i] > 100.0f || cfg->low[i] >= cfg->high[i]) return false;
    }
    if (!isfinite(cfg->vpdHot) || cfg->vpdHot < 0.1f || cfg->vpdHot > 10.0f) return false;
    if (!isfinite(cfg->vpdThresholdBoost) || cfg->vpdThresholdBoost < 0.0f || cfg->vpdThresholdBoost > 50.0f) return false;
    if (!isfinite(cfg->vpdVolumeBoost) || cfg->vpdVolumeBoost < 0.0f || cfg->vpdVolumeBoost > 5.0f) return false;

    for (uint8_t i = 0; i < IRRIGATION_SOIL_SENSOR_COUNT; i++) {
        if (cfg->soilDry[i] > 4095 || cfg->soilWet[i] > 4095 || cfg->soilDry[i] <= cfg->soilWet[i]) return false;
    }
    return true;
}

static bool is_flash_slot_erased(const irrigation_flash_record_t *slot)
{
    const uint32_t *words = (const uint32_t *)slot;
    size_t word_count = sizeof(irrigation_flash_record_t) / sizeof(uint32_t);
    for (size_t i = 0; i < word_count; i++) {
        if (words[i] != 0xFFFFFFFFUL) return false;
    }
    return true;
}

static bool is_flash_slot_valid(const irrigation_flash_record_t *slot)
{
    if (slot->header_magic != IRRIGATION_FLASH_HEADER_MAGIC) return false;
    if (slot->commit_magic != IRRIGATION_FLASH_COMMIT_MAGIC) return false;
    if (slot->format_version != IRRIGATION_FLASH_FORMAT_VER) return false;
    if (slot->payload_size != (uint16_t)sizeof(irrigation_config_t)) return false;

    size_t crc_len = offsetof(irrigation_flash_record_t, crc32);
    uint32_t expected_crc = calc_crc32(slot, crc_len);
    if (slot->crc32 != expected_crc) return false;

    return validate_config_struct(&slot->cfg);
}

bool irrigation_load_config_from_flash(void)
{
    const irrigation_flash_record_t *slots = (const irrigation_flash_record_t *)IRRIGATION_FLASH_BASE_ADDR;
    const irrigation_flash_record_t *best = NULL;

    for (uint32_t i = 0; i < IRRIGATION_FLASH_SLOT_COUNT; i++) {
        const irrigation_flash_record_t *cur = &slots[i];
        if (is_flash_slot_valid(cur)) {
            if (best == NULL || cur->sequence >= best->sequence) {
                best = cur;
            }
        }
    }

    if (best != NULL) {
        s_config = best->cfg;
        s_flash_last_seq = best->sequence;
        s_config_saved_in_flash = true;
        s_flash_save_deferred = false;
        refresh_row_state_Mirror();
        ec600n_log("[IRRIGATION FLASH] Loaded valid config (ver=%lu, seq=%lu, slice=%u s)\r\n",
                   (unsigned long)s_config.configVersion,
                   (unsigned long)s_flash_last_seq,
                   (unsigned int)s_config.autoSliceSeconds);
        return true;
    }

    s_config_saved_in_flash = false;
    return false;
}

bool irrigation_save_config_to_flash(void)
{
    const irrigation_flash_record_t *slots = (const irrigation_flash_record_t *)IRRIGATION_FLASH_BASE_ADDR;
    int32_t target_slot = -1;

    /* Find first blank slot after highest sequence to avoid erasing Sector 5 */
    for (uint32_t i = 0; i < IRRIGATION_FLASH_SLOT_COUNT; i++) {
        if (is_flash_slot_erased(&slots[i])) {
            target_slot = (int32_t)i;
            break;
        }
    }

    /* If all 512 journal slots are full, we need a sector erase */
    if (target_slot < 0) {
        if (s_system.pump || s_sched.phase != SCHED_PHASE_IDLE) {
            /* Defer sector erase until pump/valves are idle to avoid stalling actuator timing */
            s_flash_save_deferred = true;
            s_config_saved_in_flash = false;
            ec600n_log("[IRRIGATION FLASH] Sector full while active; deferring Flash erase until idle\r\n");
            return false;
        }

        HAL_FLASH_Unlock();
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                               FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

        FLASH_EraseInitTypeDef eraseInit = {0};
        uint32_t sectorError = 0;
        eraseInit.TypeErase    = FLASH_TYPEERASE_SECTORS;
        eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        eraseInit.Sector       = FLASH_SECTOR_5;
        eraseInit.NbSectors    = 1;

        if (HAL_FLASHEx_Erase(&eraseInit, &sectorError) != HAL_OK) {
            HAL_FLASH_Lock();
            s_config_saved_in_flash = false;
            ec600n_log("[IRRIGATION FLASH] Sector 5 erase failed (err=0x%lX)\r\n", (unsigned long)sectorError);
            return false;
        }
        HAL_FLASH_Lock();
        target_slot = 0;
    }

    /* Build 256-byte journal record in static buffer */
    memset(&s_flash_record_buf, 0xFF, sizeof(s_flash_record_buf));
    s_flash_record_buf.header_magic   = IRRIGATION_FLASH_HEADER_MAGIC;
    s_flash_record_buf.format_version = IRRIGATION_FLASH_FORMAT_VER;
    s_flash_record_buf.payload_size   = (uint16_t)sizeof(irrigation_config_t);
    s_flash_record_buf.config_version = s_config.configVersion;
    s_flash_record_buf.sequence       = ++s_flash_last_seq;
    s_flash_record_buf.cfg            = s_config;

    size_t crc_len = offsetof(irrigation_flash_record_t, crc32);
    s_flash_record_buf.crc32        = calc_crc32(&s_flash_record_buf, crc_len);
    s_flash_record_buf.commit_magic = IRRIGATION_FLASH_COMMIT_MAGIC;

    uintptr_t dest_addr = (uintptr_t)IRRIGATION_FLASH_BASE_ADDR + ((uintptr_t)target_slot * IRRIGATION_FLASH_RECORD_SIZE);
    const uint32_t *src_words = (const uint32_t *)&s_flash_record_buf;
    size_t total_words = sizeof(irrigation_flash_record_t) / sizeof(uint32_t);

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    /* Write words 0 .. total_words-2 first, then write commit_magic last for power-loss safety */
    bool write_ok = true;
    for (size_t w = 0; w < total_words - 1; w++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, dest_addr + (w * 4U), src_words[w]) != HAL_OK) {
            write_ok = false;
            break;
        }
    }
    if (write_ok) {
        size_t last_w = total_words - 1;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, dest_addr + (last_w * 4U), src_words[last_w]) != HAL_OK) {
            write_ok = false;
        }
    }
    HAL_FLASH_Lock();

    if (!write_ok) {
        s_config_saved_in_flash = false;
        ec600n_log("[IRRIGATION FLASH] Word program failed at slot %ld\r\n", (long)target_slot);
        return false;
    }

    /* Read-back verification */
    const irrigation_flash_record_t *written = (const irrigation_flash_record_t *)dest_addr;
    if (!is_flash_slot_valid(written) ||
        memcmp(&written->cfg, &s_config, sizeof(irrigation_config_t)) != 0) {
        s_config_saved_in_flash = false;
        ec600n_log("[IRRIGATION FLASH] Read-back verification FAILED at slot %ld\r\n", (long)target_slot);
        return false;
    }

    s_config_saved_in_flash = true;
    s_flash_save_deferred = false;
    ec600n_log("[IRRIGATION FLASH] Saved & verified slot %ld (ver=%lu, seq=%lu)\r\n",
               (long)target_slot, (unsigned long)s_config.configVersion, (unsigned long)s_flash_last_seq);
    return true;
}

/* -------------------------------------------------------------------------- */
/* Safety Interlock Checkers & Low-Level GPIO Helpers                         */
/* -------------------------------------------------------------------------- */
uint8_t irrigation_get_open_valves_count(bool v1, bool v2, bool v3)
{
    uint8_t count = 0;
    if (v1) count++;
    if (v2) count++;
    if (v3) count++;
    return count;
}

bool irrigation_is_pump_allowed(bool v1, bool v2, bool v3)
{
    if (!s_system.tank_ok) return false;
    uint8_t count = irrigation_get_open_valves_count(v1, v2, v3);
    if (strcmp(s_system.control_mode, "auto") == 0) {
        /* In AUTO mode, strictly 1 valve may be open when pump runs */
        return (count == 1);
    }
    return (count >= 1 && count <= 3);
}

static void set_valve_hw(uint8_t row, bool open)
{
    if (row < 1 || row > IRRIGATION_ROW_COUNT) return;
    uint8_t r = row - 1;
    bool prev = s_system.rows[r].valve;

    GPIO_TypeDef *port = NULL;
    uint16_t pin = 0;
    if (row == 1)      { port = valve1_GPIO_Port; pin = valve1_Pin; }
    else if (row == 2) { port = valve2_GPIO_Port; pin = valve2_Pin; }
    else if (row == 3) { port = valve3_GPIO_Port; pin = valve3_Pin; }

    if (port != NULL) {
        HAL_GPIO_WritePin(port, pin, open ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }

    s_system.rows[r].valve = open;
    if (prev != open) {
        s_last_relay_tick = HAL_GetTick();
    }
    refresh_row_state_Mirror();
}

static void set_pump_hw(bool on)
{
    bool prev = s_system.pump;
    HAL_GPIO_WritePin(motor_GPIO_Port, motor_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    s_system.pump = on;
    if (prev != on) {
        s_last_relay_tick = HAL_GetTick();
    }
    refresh_row_state_Mirror();
}

static void reset_scheduler_internal(bool cancel_jobs, const char *cancel_reason)
{
    s_sched.active_row       = -1;
    s_sched.target_row       = -1;
    s_sched.next_row         = 0;
    s_sched.slice_active_ms  = 0;
    s_sched.slice_limit_ms   = (uint32_t)s_config.autoSliceSeconds * 1000UL;
    s_sched.phase            = SCHED_PHASE_IDLE;
    s_sched.phase_elapsed_ms = 0;

    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        s_low_confirm_ms[r]  = 0;
        s_high_confirm_ms[r] = 0;
        if (cancel_jobs) {
            if (s_jobs[r].pending) {
                ec600n_log("[AUTO SCHED] Cancelled Row %u job (watered %.4f L in %lu s): %s\r\n",
                           (unsigned int)(r + 1),
                           (float)s_job_cycle_l[r],
                           (unsigned long)(s_jobs[r].active_ms / 1000ULL),
                           cancel_reason ? cancel_reason : "stopped");
                if (cancel_reason) {
                    strncpy(s_jobs[r].last_reason, cancel_reason, sizeof(s_jobs[r].last_reason) - 1);
                }
            }
            s_jobs[r].pending   = false;
            s_jobs[r].cycle_l   = 0.0f;
            s_jobs[r].active_ms = 0;
            s_job_cycle_l[r]    = 0.0;
            for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
                s_pot_cycle_l[r][j] = 0.0;
            }
        }
    }
    refresh_row_state_Mirror();
}

/* -------------------------------------------------------------------------- */
/* Hardware Actuator Control & Interlock Engine                               */
/* -------------------------------------------------------------------------- */
void irrigation_init(void)
{
    /* Safe boot state: Pump OFF first, all Valves CLOSED */
    set_pump_hw(false);
    set_valve_hw(1, false);
    set_valve_hw(2, false);
    set_valve_hw(3, false);

    s_system.seq = 0;
    s_system.tank_ok = true;
    strncpy(s_system.control_mode, "auto", sizeof(s_system.control_mode) - 1);

    memset(s_pot_daily_l, 0, sizeof(s_pot_daily_l));
    memset(s_pot_cycle_l, 0, sizeof(s_pot_cycle_l));
    memset(s_row_daily_l, 0, sizeof(s_row_daily_l));
    memset(s_job_cycle_l, 0, sizeof(s_job_cycle_l));
    memset(s_jobs, 0, sizeof(s_jobs));

    s_row1_last_trig_year = -1;
    s_row1_last_trig_mon  = -1;
    s_row1_last_trig_date = -1;
    s_row1_last_trig_hour = -1;
    s_row1_last_trig_min  = -1;
    s_last_rtc_valid      = false;

    for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
        s_system.rows[i].valve      = false;
        s_system.rows[i].daily_l    = 0.0f;
        s_system.rows[i].flow_lpm   = 0.0f;
        s_system.rows[i].mode       = ROW_MODE_IDLE;
        s_system.rows[i].pending    = false;
        s_system.rows[i].cycle_l    = 0.0f;
        s_system.rows[i].active_sec = 0;
        s_uncalib_reported[i]       = false;
    }

    reset_scheduler_internal(true, NULL);

    /* Load persisted configuration from Flash Sector 5 if available */
    (void)irrigation_load_config_from_flash();
    s_sched.slice_limit_ms = (uint32_t)s_config.autoSliceSeconds * 1000UL;
    update_rtc_day_baseline();

    ec600n_log("[IRRIGATION] Initialized: Pump(PB4)=OFF, Valves(PB5,PB8,PB9)=OFF, Device='%s'\r\n",
               s_system.device_id);
}

void irrigation_emergency_stop(void)
{
    /* Rule 4: Stop pump FIRST before closing valves */
    set_pump_hw(false);
    set_valve_hw(1, false);
    set_valve_hw(2, false);
    set_valve_hw(3, false);

    reset_scheduler_internal(true, "Dung khan cap E-STOP");

    for (int i = 0; i < IRRIGATION_ROW_COUNT; i++) {
        s_jobs[i].soak_remaining_ms = 0;
        if (s_system.rows[i].mode != ROW_MODE_FAULT_LOCKED) {
            s_system.rows[i].mode = ROW_MODE_IDLE;
        }
    }

    strncpy(s_system.control_mode, "manual", sizeof(s_system.control_mode) - 1);
    refresh_row_state_Mirror();
    ec600n_log("[IRRIGATION SAFETY] EMERGENCY STOP: Pump & all valves deactivated!\r\n");
}

bool irrigation_set_row_valve(uint8_t row, bool open)
{
    if (row < 1 || row > IRRIGATION_ROW_COUNT) return false;

    /* Enforce single-valve constraint in AUTO mode */
    if (open && strcmp(s_system.control_mode, "auto") == 0) {
        for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
            if (i != (row - 1) && s_system.rows[i].valve) {
                ec600n_log("[IRRIGATION SAFETY] Denied opening Row %u valve in AUTO: Row %u valve already open!\r\n",
                           row, (unsigned int)(i + 1));
                return false;
            }
        }
    }

    /* If closing the last open valve while pump is running, stop pump FIRST */
    if (!open && s_system.pump) {
        bool v[3] = { s_system.rows[0].valve, s_system.rows[1].valve, s_system.rows[2].valve };
        v[row - 1] = false;
        if (!v[0] && !v[1] && !v[2]) {
            ec600n_log("[IRRIGATION SAFETY] Closing last open valve -> Stopping pump PB4 first.\r\n");
            set_pump_hw(false);
        }
    }

    set_valve_hw(row, open);

    ec600n_log("[IRRIGATION] Row %u Valve -> %s (flow: %.4f L/min)\r\n",
               row, open ? "OPEN" : "CLOSED", s_system.rows[row - 1].flow_lpm);
    return true;
}

bool irrigation_set_pump(bool on)
{
    if (on) {
        if (!s_system.tank_ok) {
            ec600n_log("[IRRIGATION SAFETY] Pump start denied: Water tank is EMPTY!\r\n");
            return false;
        }
        if (!irrigation_is_pump_allowed(s_system.rows[0].valve, s_system.rows[1].valve, s_system.rows[2].valve)) {
            ec600n_log("[IRRIGATION SAFETY] Pump start denied by valve interlock!\r\n");
            return false;
        }
        set_pump_hw(true);
        ec600n_log("[IRRIGATION] Motor Pump (PB4) -> STARTED\r\n");
    } else {
        set_pump_hw(false);
        ec600n_log("[IRRIGATION] Motor Pump (PB4) -> STOPPED\r\n");
        if (s_flash_save_deferred && s_sched.phase == SCHED_PHASE_IDLE) {
            (void)irrigation_save_config_to_flash();
        }
    }
    return true;
}

void irrigation_set_control_mode(const char *mode)
{
    if (mode == NULL) return;
    if (strcmp(mode, "auto") == 0) {
        /* MANUAL -> AUTO: Stop pump and close ALL valves first before handing control to scheduler */
        set_pump_hw(false);
        for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
            set_valve_hw(i + 1, false);
            if (s_system.rows[i].mode == ROW_MODE_MANUAL || s_system.rows[i].mode == ROW_MODE_AUTO) {
                s_system.rows[i].mode = (s_jobs[i].soak_remaining_ms > 0) ? ROW_MODE_SOAKING : ROW_MODE_IDLE;
            }
        }
        strncpy(s_system.control_mode, "auto", sizeof(s_system.control_mode) - 1);
        reset_scheduler_internal(true, NULL);
        ec600n_log("[IRRIGATION] Control Mode changed to AUTO (all manual outputs cleared)\r\n");
    } else if (strcmp(mode, "manual") == 0) {
        /* AUTO -> MANUAL: Stop AUTO outputs, cancel active/queued AUTO demands, log partial water */
        set_pump_hw(false);
        for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
            set_valve_hw(i + 1, false);
            if (s_system.rows[i].mode == ROW_MODE_AUTO) {
                s_system.rows[i].mode = ROW_MODE_IDLE;
            }
        }
        strncpy(s_system.control_mode, "manual", sizeof(s_system.control_mode) - 1);
        reset_scheduler_internal(true, "Chuyen sang che do MANUAL");
        ec600n_log("[IRRIGATION] Control Mode changed to MANUAL (AUTO jobs canceled)\r\n");
    }
}

void irrigation_set_tank_ok(bool ok)
{
    bool prev = s_system.tank_ok;
    s_system.tank_ok = ok;
    if (!ok) {
        if (s_system.pump || s_system.rows[0].valve || s_system.rows[1].valve || s_system.rows[2].valve ||
            s_jobs[0].pending || s_jobs[1].pending || s_jobs[2].pending) {
            ec600n_log("[IRRIGATION SAFETY] Tank empty detected! Shutting off pump & closing valves.\r\n");
            set_pump_hw(false);
            set_valve_hw(1, false);
            set_valve_hw(2, false);
            set_valve_hw(3, false);
            for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
                if (s_system.rows[i].mode == ROW_MODE_AUTO || s_system.rows[i].mode == ROW_MODE_MANUAL) {
                    s_system.rows[i].mode = ROW_MODE_IDLE;
                }
            }
            reset_scheduler_internal(true, "Bon nuoc can (tank_empty)");
            if (prev) {
                emit_event("tank_empty", 0, false, 0.0f, "Bon nuoc can, dung bom va huy dot tuoi");
            }
        }
    }
}

void irrigation_clear_fault(void)
{
    for (int i = 0; i < IRRIGATION_ROW_COUNT; i++) {
        if (s_system.rows[i].mode == ROW_MODE_FAULT_LOCKED) {
            s_system.rows[i].mode = ROW_MODE_IDLE;
        }
        s_uncalib_reported[i] = false;
    }
    ec600n_log("[IRRIGATION] Fault cleared on all rows\r\n");
}

void irrigation_get_system_state(irrigation_system_state_t *state)
{
    if (state != NULL) {
        refresh_row_state_Mirror();
        *state = s_system;
    }
}

const irrigation_config_t* irrigation_get_config(void)
{
    return &s_config;
}

void irrigation_get_state(irrigation_state_t *state)
{
    if (state != NULL) {
        state->pump   = s_system.pump;
        state->valve1 = s_system.rows[0].valve;
        state->valve2 = s_system.rows[1].valve;
        state->valve3 = s_system.rows[2].valve;
    }
}

irrigation_status_t irrigation_apply_state(const irrigation_state_t *target, irrigation_state_t *actual)
{
    if (target == NULL) return IRRIGATION_ERR_PARAM;

    /* Reject multi-valve or manual override if currently in AUTO mode */
    if (strcmp(s_system.control_mode, "auto") == 0) {
        uint8_t req_count = irrigation_get_open_valves_count(target->valve1, target->valve2, target->valve3);
        if (req_count > 1) {
            if (actual != NULL) irrigation_get_state(actual);
            return IRRIGATION_ERR_PARAM;
        }
    }

    /* Hydraulic Sequencing:
     * If stopping pump, stop pump BEFORE closing valves.
     * If starting pump, open valves BEFORE starting pump.
     */
    if (!target->pump && s_system.pump) {
        set_pump_hw(false);
    }

    if (target->valve1) irrigation_set_row_valve(1, true);
    if (target->valve2) irrigation_set_row_valve(2, true);
    if (target->valve3) irrigation_set_row_valve(3, true);

    if (!target->valve1) irrigation_set_row_valve(1, false);
    if (!target->valve2) irrigation_set_row_valve(2, false);
    if (!target->valve3) irrigation_set_row_valve(3, false);

    bool ok = true;
    if (target->pump) {
        ok = irrigation_set_pump(true);
    }

    if (actual != NULL) {
        irrigation_get_state(actual);
    }

    return (target->pump && !ok) ? IRRIGATION_WARN_INTERLOCK_TRIPPED : IRRIGATION_OK;
}

irrigation_status_t irrigation_set_state(bool pump, bool v1, bool v2, bool v3)
{
    irrigation_state_t t = { .pump = pump, .valve1 = v1, .valve2 = v2, .valve3 = v3 };
    return irrigation_apply_state(&t, NULL);
}

/* -------------------------------------------------------------------------- */
/* Science, Physics, Water Integration & Round-Robin AUTO Scheduler           */
/* -------------------------------------------------------------------------- */
float irrigation_calc_vpd(float temp_c, float rh_pct)
{
    if (!isfinite(temp_c) || !isfinite(rh_pct)) return 0.0f;
    float es = 0.6108f * expf((17.27f * temp_c) / (temp_c + 237.3f));
    float ea = es * (rh_pct / 100.0f);
    float vpd = es - ea;
    return (vpd < 0.0f) ? 0.0f : vpd;
}

float irrigation_calc_soil_pct(uint8_t sensor_idx, uint16_t adc_raw)
{
    if (sensor_idx >= IRRIGATION_SOIL_SENSOR_COUNT) return 0.0f;

    uint16_t dry = s_config.soilDry[sensor_idx];
    uint16_t wet = s_config.soilWet[sensor_idx];

    if (dry <= wet) return 0.0f;
    if (adc_raw >= dry) return 0.0f;
    if (adc_raw <= wet) return 100.0f;

    float pct = (float)(dry - adc_raw) * 100.0f / (float)(dry - wet);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return pct;
}

static void integrate_water_ms(uint32_t dt_ms)
{
    if (dt_ms == 0) {
        refresh_row_state_Mirror();
        return;
    }

    if (s_system.pump) {
        double dt_hours = (double)dt_ms / 3600000.0;
        for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
            if (s_system.rows[r].valve) {
                if (irrigation_is_row_calibrated(r + 1)) {
                    double dv_row = 0.0;
                    for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
                        double dv_pot = (double)s_config.potDripRateLph[r][j] * dt_hours;
                        s_pot_daily_l[r][j] += dv_pot;
                        if (s_jobs[r].pending) {
                            s_pot_cycle_l[r][j] += dv_pot;
                        }
                        dv_row += dv_pot;
                    }
                    s_row_daily_l[r] += dv_row;
                    if (s_jobs[r].pending) {
                        s_job_cycle_l[r] += dv_row;
                        s_jobs[r].cycle_l = (float)s_job_cycle_l[r];
                    }
                }
                if (s_jobs[r].pending) {
                    s_jobs[r].active_ms += dt_ms;
                }
                if (s_sched.active_row == (int8_t)r && s_sched.phase == SCHED_PHASE_RUNNING) {
                    s_sched.slice_active_ms += dt_ms;
                }
            }
        }
    }
    refresh_row_state_Mirror();
}

static bool is_row_eligible_for_slice(uint8_t r)
{
    if (r >= IRRIGATION_ROW_COUNT) return false;
    if (!s_jobs[r].pending) return false;
    if (s_jobs[r].soak_remaining_ms > 0) return false;
    if (s_system.rows[r].mode == ROW_MODE_FAULT_LOCKED) return false;
    return true;
}

static int8_t find_next_eligible_row(uint8_t start_row, int8_t exclude_row)
{
    for (uint8_t k = 0; k < IRRIGATION_ROW_COUNT; k++) {
        uint8_t cand = (uint8_t)((start_row + k) % IRRIGATION_ROW_COUNT);
        if ((int8_t)cand == exclude_row) continue;
        if (is_row_eligible_for_slice(cand)) {
            return (int8_t)cand;
        }
    }
    return -1;
}

static bool eval_row_soil_moisture(uint8_t row_idx, const float soil_pct[4], float *avg_out)
{
    if (soil_pct == NULL || row_idx < 1 || row_idx > 2) return false;
    uint8_t s0 = (row_idx == 1) ? 0 : 2;
    uint8_t s1 = s0 + 1;

    bool ok0 = s_soil_sensor_ok[s0] && isfinite(soil_pct[s0]) && (soil_pct[s0] >= 0.0f && soil_pct[s0] <= 100.0f);
    bool ok1 = s_soil_sensor_ok[s1] && isfinite(soil_pct[s1]) && (soil_pct[s1] >= 0.0f && soil_pct[s1] <= 100.0f);

    if (!ok0 && !ok1) return false;

    float v0 = soil_pct[s0];
    float v1 = soil_pct[s1];

    /* If both read near 0% simultaneously (< 0.5%), treat as disconnected/invalid rather than dry soil */
    if ((!ok0 || v0 <= 0.5f) && (!ok1 || v1 <= 0.5f)) {
        return false;
    }

    if (!ok0 || (v0 <= 0.5f && v1 >= 10.0f)) {
        *avg_out = v1;
        return true;
    }
    if (!ok1 || (v1 <= 0.5f && v0 >= 10.0f)) {
        *avg_out = v0;
        return true;
    }

    *avg_out = (v0 + v1) * 0.5f;
    return true;
}

void irrigation_step_physics(uint32_t delta_ms, const float soil_pct[4], float temp_c, float rh_pct)
{
    /* ====================================================================== */
    /* STEP 1: Integrate water & active time of old output state up to now,   */
    /*         handling 00:00 (UTC+7) midnight day rollover accurately.       */
    /* ====================================================================== */
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    bool rtc_ok = rtc_get_time_date(&sTime, &sDate);

    if (rtc_ok) {
        if (!s_last_rtc_valid) {
            s_last_rtc_valid = true;
            s_last_rtc_year  = sDate.Year;
            s_last_rtc_month = sDate.Month;
            s_last_rtc_date  = sDate.Date;
            integrate_water_ms(delta_ms);
        } else if (sDate.Year != s_last_rtc_year ||
                   sDate.Month != s_last_rtc_month ||
                   sDate.Date != s_last_rtc_date) {
            /* Midnight rollover detected */
            uint32_t sec_into_new_day = (uint32_t)sTime.Hours * 3600UL +
                                        (uint32_t)sTime.Minutes * 60UL +
                                        (uint32_t)sTime.Seconds;
            uint32_t ms_after_midnight = sec_into_new_day * 1000UL;
            if (sec_into_new_day < 60UL && ms_after_midnight < delta_ms) {
                uint32_t ms_before_midnight = delta_ms - ms_after_midnight;
                integrate_water_ms(ms_before_midnight);
                irrigation_reset_daily_water(0);
                integrate_water_ms(ms_after_midnight);
            } else {
                irrigation_reset_daily_water(0);
                integrate_water_ms(delta_ms);
            }
            s_last_rtc_year  = sDate.Year;
            s_last_rtc_month = sDate.Month;
            s_last_rtc_date  = sDate.Date;
        } else {
            integrate_water_ms(delta_ms);
        }
    } else {
        integrate_water_ms(delta_ms);
    }

    /* ====================================================================== */
    /* STEP 2: Process E-STOP / Tank Empty / Safety Interlock & Mode checks   */
    /* ====================================================================== */
    if (!s_system.tank_ok) {
        if (s_system.pump || s_system.rows[0].valve || s_system.rows[1].valve || s_system.rows[2].valve ||
            s_jobs[0].pending || s_jobs[1].pending || s_jobs[2].pending) {
            irrigation_set_tank_ok(false);
        }
        return;
    }

    if (strcmp(s_system.control_mode, "auto") != 0) {
        /* In MANUAL mode: enforce basic safety interlock (stop pump if all valves closed) */
        bool any_valve = (s_system.rows[0].valve || s_system.rows[1].valve || s_system.rows[2].valve);
        if (s_system.pump && !any_valve) {
            set_pump_hw(false);
        }
        return;
    }

    /* Hard invariant in AUTO: never allow >1 valve open simultaneously */
    uint8_t open_cnt = irrigation_get_open_valves_count(s_system.rows[0].valve,
                                                        s_system.rows[1].valve,
                                                        s_system.rows[2].valve);
    if (open_cnt > 1) {
        set_pump_hw(false);
        for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
            if ((int8_t)i != s_sched.active_row) {
                set_valve_hw(i + 1, false);
            }
        }
    }

    /* ====================================================================== */
    /* STEP 3: Update soak timers, sensors, schedules & row demands           */
    /* ====================================================================== */
    for (uint8_t r = 1; r < IRRIGATION_ROW_COUNT; r++) {
        if (s_jobs[r].soak_remaining_ms > 0) {
            if (delta_ms >= s_jobs[r].soak_remaining_ms) {
                s_jobs[r].soak_remaining_ms = 0;
                if (s_system.rows[r].mode == ROW_MODE_SOAKING) {
                    s_system.rows[r].mode = ROW_MODE_IDLE;
                    ec600n_log("[AUTO] Hang %c ket thuc ngam nuoc (soak), tro ve IDLE\r\n", 'A' + r);
                }
            } else {
                s_jobs[r].soak_remaining_ms -= delta_ms;
                if (s_system.rows[r].mode != ROW_MODE_FAULT_LOCKED) {
                    s_system.rows[r].mode = ROW_MODE_SOAKING;
                }
            }
        }
    }

    /* 3a. Row A (r = 0): RTC Schedule evaluation (1..24 slots) */
    if (rtc_ok) {
        bool slot_matched = false;
        for (uint8_t k = 0; k < s_config.scheduleCount; k++) {
            if (sTime.Hours == s_config.scheduleHour[k] && sTime.Minutes == s_config.scheduleMinute[k]) {
                slot_matched = true;
                break;
            }
        }

        if (slot_matched) {
            bool already_trig = (s_row1_last_trig_year == (int)sDate.Year &&
                                 s_row1_last_trig_mon  == (int)sDate.Month &&
                                 s_row1_last_trig_date == (int)sDate.Date &&
                                 s_row1_last_trig_hour == (int)sTime.Hours &&
                                 s_row1_last_trig_min  == (int)sTime.Minutes);
            if (!already_trig) {
                /* Mark schedule slot processed immediately upon match (even if queued behind B/C) */
                s_row1_last_trig_year = (int)sDate.Year;
                s_row1_last_trig_mon  = (int)sDate.Month;
                s_row1_last_trig_date = (int)sDate.Date;
                s_row1_last_trig_hour = (int)sTime.Hours;
                s_row1_last_trig_min  = (int)sTime.Minutes;

                if (s_system.rows[0].mode == ROW_MODE_FAULT_LOCKED) {
                    ec600n_log("[AUTO SCHED] Hang A dang FAULT_LOCKED, bo qua moc %02u:%02u\r\n",
                               sTime.Hours, sTime.Minutes);
                } else if (s_jobs[0].pending) {
                    /* Do not stack infinite overlapping batches for Row A */
                    ec600n_log("[AUTO SCHED] Bo qua moc lich chong lan Hang A (%02u:%02u): dot cu dang chay/cho\r\n",
                               sTime.Hours, sTime.Minutes);
                } else {
                    bool use_dur = (strcmp(s_config.row1Mode, "duration") == 0);
                    if (!use_dur && !irrigation_is_row_calibrated(1)) {
                        if (!s_uncalib_reported[0]) {
                            s_uncalib_reported[0] = true;
                            emit_event("sensor_fault", 1, false, 0.0f, "Chua hieu chuan luu luong voi Hang A");
                        }
                        strncpy(s_jobs[0].last_reason, "chua hieu chuan", sizeof(s_jobs[0].last_reason) - 1);
                    } else {
                        s_jobs[0].pending              = true;
                        s_jobs[0].cycle_l              = 0.0f;
                        s_jobs[0].active_ms            = 0;
                        s_jobs[0].soak_remaining_ms    = 0;
                        s_jobs[0].snapshot_use_duration = use_dur;
                        s_jobs[0].snapshot_duration_ms = (uint32_t)s_config.row1DurationSec * 1000UL;
                        s_jobs[0].snapshot_target_l    = s_config.targetL[0];
                        s_jobs[0].snapshot_soil_high   = 100.0f;
                        s_jobs[0].snapshot_max_ms      = (uint32_t)s_config.maxSeconds[0] * 1000UL;
                        s_jobs[0].snapshot_soak_ms     = 0;
                        s_jobs[0].job_id               = ++s_next_job_id;
                        s_job_cycle_l[0]               = 0.0;
                        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) s_pot_cycle_l[0][j] = 0.0;
                        snprintf(s_jobs[0].last_reason, sizeof(s_jobs[0].last_reason),
                                 "Lich %02u:%02u (%s)", sTime.Hours, sTime.Minutes, s_config.row1Mode);
                        ec600n_log("[AUTO SCHED] Tao nhu cau Hang A theo lich %02u:%02u (mode=%s)\r\n",
                                   sTime.Hours, sTime.Minutes, s_config.row1Mode);
                    }
                }
            }
        }
    }

    /* 3b. Row B (r = 1) & Row C (r = 2): Soil moisture + VPD demand creation & waiting checks */
    float vpd = s_env_sensor_ok ? irrigation_calc_vpd(temp_c, rh_pct) : 0.0f;
    float c_boost    = (vpd >= s_config.vpdHot) ? s_config.vpdThresholdBoost : 0.0f;
    float c_vol_mult = (vpd >= s_config.vpdHot) ? (1.0f + s_config.vpdVolumeBoost) : 1.0f;

    float row_avg_soil[IRRIGATION_ROW_COUNT] = { 0.0f, 0.0f, 0.0f };
    bool  row_soil_valid[IRRIGATION_ROW_COUNT] = { false, false, false };

    for (uint8_t r = 1; r < IRRIGATION_ROW_COUNT; r++) {
        row_soil_valid[r] = eval_row_soil_moisture(r, soil_pct, &row_avg_soil[r]);

        if (!row_soil_valid[r]) {
            s_low_confirm_ms[r]  = 0;
            s_high_confirm_ms[r] = 0;
            continue;
        }

        float low_thr  = (r == 2) ? (s_config.low[1] + c_boost)  : s_config.low[0];
        float high_thr = (r == 2) ? (s_config.high[1] + c_boost) : s_config.high[0];
        float targ_l   = (r == 2) ? (s_config.targetL[2] * c_vol_mult) : s_config.targetL[1];

        if (!s_jobs[r].pending &&
            s_jobs[r].soak_remaining_ms == 0 &&
            s_system.rows[r].mode != ROW_MODE_FAULT_LOCKED) {
            if (row_avg_soil[r] < low_thr) {
                s_low_confirm_ms[r] += delta_ms;
                if (s_low_confirm_ms[r] >= 2000U) {
                    s_low_confirm_ms[r]  = 0;
                    s_high_confirm_ms[r] = 0;

                    if (!irrigation_is_row_calibrated(r + 1) && s_config.maxSeconds[r] == 0) {
                        if (!s_uncalib_reported[r]) {
                            s_uncalib_reported[r] = true;
                            char msg[64];
                            snprintf(msg, sizeof(msg), "Chua hieu chuan luu luong voi Hang %c", 'A' + r);
                            emit_event("sensor_fault", r + 1, false, 0.0f, msg);
                        }
                        strncpy(s_jobs[r].last_reason, "chua hieu chuan", sizeof(s_jobs[r].last_reason) - 1);
                    } else {
                        s_jobs[r].pending               = true;
                        s_jobs[r].cycle_l               = 0.0f;
                        s_jobs[r].active_ms             = 0;
                        s_jobs[r].soak_remaining_ms     = 0;
                        s_jobs[r].snapshot_use_duration = false;
                        s_jobs[r].snapshot_duration_ms  = 0;
                        s_jobs[r].snapshot_target_l     = targ_l;
                        s_jobs[r].snapshot_soil_high    = high_thr;
                        s_jobs[r].snapshot_max_ms       = (uint32_t)s_config.maxSeconds[r] * 1000UL;
                        s_jobs[r].snapshot_soak_ms      = (uint32_t)s_config.soakSeconds[r - 1] * 1000UL;
                        s_jobs[r].job_id                = ++s_next_job_id;
                        s_job_cycle_l[r]                = 0.0;
                        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) s_pot_cycle_l[r][j] = 0.0;
                        snprintf(s_jobs[r].last_reason, sizeof(s_jobs[r].last_reason),
                                 "Am TB %.1f%% < %.1f%%", row_avg_soil[r], low_thr);
                        ec600n_log("[AUTO SCHED] Tao nhu cau Hang %c (am %.1f%% < %.1f%%)\r\n",
                                   'A' + r, row_avg_soil[r], low_thr);
                    }
                }
            } else {
                s_low_confirm_ms[r] = 0;
            }
        }
        /* If Row B/C is waiting for its slice and moisture already reached stop threshold, finish without opening valve */
        else if (s_jobs[r].pending && s_sched.active_row != (int8_t)r) {
            if (row_avg_soil[r] >= s_jobs[r].snapshot_soil_high) {
                s_high_confirm_ms[r] += delta_ms;
                if (s_high_confirm_ms[r] >= 1500U) {
                    s_high_confirm_ms[r] = 0;
                    s_jobs[r].pending = false;
                    snprintf(s_jobs[r].last_reason, sizeof(s_jobs[r].last_reason),
                             "Dat nguong am cao khi dang cho (%.1f%% >= %.1f%%)",
                             row_avg_soil[r], s_jobs[r].snapshot_soil_high);
                    if (s_jobs[r].active_ms > 0 && s_jobs[r].snapshot_soak_ms > 0) {
                        s_jobs[r].soak_remaining_ms = s_jobs[r].snapshot_soak_ms;
                        s_system.rows[r].mode = ROW_MODE_SOAKING;
                        emit_event("soil_high", r + 1, true, (float)s_job_cycle_l[r], s_jobs[r].last_reason);
                    } else {
                        s_system.rows[r].mode = ROW_MODE_IDLE;
                    }
                    ec600n_log("[AUTO SCHED] Hang %c ket thuc nhu cau khi dang cho: %s\r\n",
                               'A' + r, s_jobs[r].last_reason);
                }
            } else {
                s_high_confirm_ms[r] = 0;
            }
        }
    }

    /* ====================================================================== */
    /* STEP 4: Check if currently active row finished batch or hit maxSeconds */
    /* ====================================================================== */
    if (s_sched.active_row >= 0 && s_sched.active_row < IRRIGATION_ROW_COUNT) {
        uint8_t r = (uint8_t)s_sched.active_row;
        bool stop_batch  = false;
        char ev_type[32] = "target_volume";
        char stop_reason[64] = {0};

        if (!s_jobs[r].pending || s_system.rows[r].mode == ROW_MODE_FAULT_LOCKED) {
            stop_batch = true;
            strncpy(ev_type, "manual_stop", sizeof(ev_type) - 1);
            strncpy(stop_reason, "Huy dot do trang thai khoa/huy", sizeof(stop_reason) - 1);
        } else if (r == 0) {
            /* Row A stop conditions */
            if (s_jobs[0].snapshot_use_duration) {
                if (s_jobs[0].active_ms >= s_jobs[0].snapshot_duration_ms) {
                    stop_batch = true;
                    strncpy(ev_type, "target_volume", sizeof(ev_type) - 1);
                    snprintf(stop_reason, sizeof(stop_reason), "Hang A dat thoi luong (%lu s)",
                             (unsigned long)(s_jobs[0].snapshot_duration_ms / 1000UL));
                }
            } else if (irrigation_is_row_calibrated(1)) {
                if (s_job_cycle_l[0] + 1e-6 >= (double)s_jobs[0].snapshot_target_l) {
                    stop_batch = true;
                    strncpy(ev_type, "target_volume", sizeof(ev_type) - 1);
                    snprintf(stop_reason, sizeof(stop_reason), "Hang A dat the tich (%.4f L)",
                             s_jobs[0].snapshot_target_l);
                }
            }
        } else {
            /* Row B or C stop conditions */
            if (row_soil_valid[r] && row_avg_soil[r] >= s_jobs[r].snapshot_soil_high) {
                s_high_confirm_ms[r] += delta_ms;
                if (s_high_confirm_ms[r] >= 1500U) {
                    stop_batch = true;
                    strncpy(ev_type, "soil_high", sizeof(ev_type) - 1);
                    snprintf(stop_reason, sizeof(stop_reason), "Hang %c dat nguong am cao (%.1f%% >= %.1f%%)",
                             'A' + r, row_avg_soil[r], s_jobs[r].snapshot_soil_high);
                }
            } else {
                s_high_confirm_ms[r] = 0;
            }

            if (!stop_batch && irrigation_is_row_calibrated(r + 1)) {
                if (s_job_cycle_l[r] + 1e-6 >= (double)s_jobs[r].snapshot_target_l) {
                    stop_batch = true;
                    strncpy(ev_type, "target_volume", sizeof(ev_type) - 1);
                    snprintf(stop_reason, sizeof(stop_reason), "Hang %c dat the tich muc tieu (%.4f L)",
                             'A' + r, s_jobs[r].snapshot_target_l);
                }
            }
        }

        /* Safety maxSeconds limit across all slices of the batch */
        if (!stop_batch && s_jobs[r].snapshot_max_ms > 0 && s_jobs[r].active_ms >= s_jobs[r].snapshot_max_ms) {
            stop_batch = true;
            strncpy(ev_type, "max_time", sizeof(ev_type) - 1);
            snprintf(stop_reason, sizeof(stop_reason), "Hang %c dat gioi han an toan (%lu s)",
                     'A' + r, (unsigned long)(s_jobs[r].snapshot_max_ms / 1000UL));
        }

        if (stop_batch) {
            float finished_cycle_l = (float)s_job_cycle_l[r];
            s_jobs[r].pending = false;
            s_high_confirm_ms[r] = 0;
            s_low_confirm_ms[r]  = 0;
            snprintf(s_jobs[r].last_reason, sizeof(s_jobs[r].last_reason), "%s", stop_reason);

            if (r >= 1 && s_jobs[r].snapshot_soak_ms > 0 && s_system.rows[r].mode != ROW_MODE_FAULT_LOCKED) {
                s_jobs[r].soak_remaining_ms = s_jobs[r].snapshot_soak_ms;
                s_system.rows[r].mode = ROW_MODE_SOAKING;
            } else if (s_system.rows[r].mode != ROW_MODE_FAULT_LOCKED) {
                s_system.rows[r].mode = ROW_MODE_IDLE;
            }

            ec600n_log("[AUTO SCHED] Ket thuc dot Hang %c: %s (cycle_l=%.4f L)\r\n",
                       'A' + r, stop_reason, finished_cycle_l);
            emit_event(ev_type, r + 1, true, finished_cycle_l, stop_reason);

            /* Advance round-robin search starting from next row after r */
            s_sched.next_row   = (uint8_t)((r + 1) % IRRIGATION_ROW_COUNT);
            s_sched.target_row = find_next_eligible_row(s_sched.next_row, -1);

            /* Transition through non-blocking hydraulic sequence: stop pump first */
            if (s_system.pump) {
                set_pump_hw(false);
                s_sched.phase = SCHED_PHASE_STOP_PUMP;
                s_sched.phase_elapsed_ms = 0;
            } else {
                set_valve_hw(r + 1, false);
                s_sched.active_row = -1;
                s_sched.phase = SCHED_PHASE_CLOSE_OLD_VALVE;
                s_sched.phase_elapsed_ms = 0;
            }
        }
    }

    /* ====================================================================== */
    /* STEP 5: Check slice expiration (yield if another row needs water,      */
    /*         or continue seamlessly if this row is the only eligible one)   */
    /* ====================================================================== */
    if (s_sched.phase == SCHED_PHASE_RUNNING &&
        s_sched.active_row >= 0 &&
        s_sched.slice_active_ms >= s_sched.slice_limit_ms) {

        uint8_t r = (uint8_t)s_sched.active_row;
        uint8_t search_start = (uint8_t)((r + 1) % IRRIGATION_ROW_COUNT);
        int8_t other = find_next_eligible_row(search_start, (int8_t)r);

        if (other >= 0) {
            /* Another row is waiting -> yield slice, preserve batch progress */
            s_sched.next_row   = (uint8_t)other;
            s_sched.target_row = other;
            if (s_system.rows[r].mode == ROW_MODE_AUTO) {
                s_system.rows[r].mode = ROW_MODE_IDLE;
            }
            snprintf(s_jobs[r].last_reason, sizeof(s_jobs[r].last_reason),
                     "Nhuong luot sang Hang %c (da tuoi %.4f L / %lu s)",
                     'A' + other, (float)s_job_cycle_l[r], (unsigned long)(s_jobs[r].active_ms / 1000ULL));

            ec600n_log("[AUTO SCHED] Hang %c het luot (%lu s) -> Nhuong sang Hang %c\r\n",
                       'A' + r, (unsigned long)(s_sched.slice_limit_ms / 1000UL), 'A' + other);
            emit_event("slice_yield", r + 1, true, (float)s_job_cycle_l[r], s_jobs[r].last_reason);

            set_pump_hw(false);
            s_sched.phase = SCHED_PHASE_STOP_PUMP;
            s_sched.phase_elapsed_ms = 0;
        } else {
            /* Only this row has eligible demand -> continue across slice boundary without toggling valve/pump */
            s_sched.slice_active_ms = 0;
            s_sched.slice_limit_ms  = (uint32_t)s_config.autoSliceSeconds * 1000UL;
            ec600n_log("[AUTO SCHED] Chi con Hang %c co nhu cau -> Tiep tuc luot moi (%u s) khong dong van\r\n",
                       'A' + r, (unsigned int)s_config.autoSliceSeconds);
        }
    }

    /* ====================================================================== */
    /* STEP 6 & 7: Non-blocking Hydraulic Valve & Pump Transition Machine     */
    /* ====================================================================== */
    switch (s_sched.phase) {
        case SCHED_PHASE_IDLE: {
            int8_t cand = find_next_eligible_row(s_sched.next_row, -1);
            if (cand >= 0) {
                s_sched.target_row = cand;
                if (s_system.pump) {
                    set_pump_hw(false);
                    s_sched.phase = SCHED_PHASE_STOP_PUMP;
                    s_sched.phase_elapsed_ms = 0;
                } else if (s_system.rows[0].valve || s_system.rows[1].valve || s_system.rows[2].valve) {
                    for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
                        if (s_system.rows[i].valve) set_valve_hw(i + 1, false);
                    }
                    s_sched.active_row = -1;
                    s_sched.phase = SCHED_PHASE_CLOSE_OLD_VALVE;
                    s_sched.phase_elapsed_ms = 0;
                } else {
                    set_valve_hw((uint8_t)(cand + 1), true);
                    s_system.rows[cand].mode = ROW_MODE_AUTO;
                    s_sched.active_row       = cand;
                    s_sched.phase            = SCHED_PHASE_OPEN_NEW_VALVE;
                    s_sched.phase_elapsed_ms = 0;
                }
            }
            break;
        }

        case SCHED_PHASE_STOP_PUMP: {
            if (s_system.pump) {
                set_pump_hw(false);
            }
            s_sched.phase_elapsed_ms += delta_ms;
            if (s_sched.phase_elapsed_ms >= AUTO_PUMP_STOP_WAIT_MS) {
                for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
                    if (s_system.rows[i].valve) {
                        set_valve_hw(i + 1, false);
                    }
                }
                s_sched.active_row       = -1;
                s_sched.phase            = SCHED_PHASE_CLOSE_OLD_VALVE;
                s_sched.phase_elapsed_ms = 0;
            }
            break;
        }

        case SCHED_PHASE_CLOSE_OLD_VALVE: {
            s_sched.phase_elapsed_ms += delta_ms;
            if (s_sched.phase_elapsed_ms >= AUTO_VALVE_CLOSE_WAIT_MS) {
                int8_t next = s_sched.target_row;
                if (next < 0 || !is_row_eligible_for_slice((uint8_t)next)) {
                    next = find_next_eligible_row(s_sched.next_row, -1);
                }
                if (next >= 0) {
                    set_valve_hw((uint8_t)(next + 1), true);
                    s_system.rows[next].mode = ROW_MODE_AUTO;
                    s_sched.active_row       = next;
                    s_sched.target_row       = next;
                    s_sched.phase            = SCHED_PHASE_OPEN_NEW_VALVE;
                    s_sched.phase_elapsed_ms = 0;
                } else {
                    s_sched.active_row       = -1;
                    s_sched.target_row       = -1;
                    s_sched.phase            = SCHED_PHASE_IDLE;
                    s_sched.phase_elapsed_ms = 0;
                    if (s_flash_save_deferred) {
                        (void)irrigation_save_config_to_flash();
                    }
                }
            }
            break;
        }

        case SCHED_PHASE_OPEN_NEW_VALVE: {
            if (s_sched.active_row < 0 || !is_row_eligible_for_slice((uint8_t)s_sched.active_row)) {
                if (s_sched.active_row >= 0) {
                    set_valve_hw((uint8_t)(s_sched.active_row + 1), false);
                }
                s_sched.active_row       = -1;
                s_sched.phase            = SCHED_PHASE_CLOSE_OLD_VALVE;
                s_sched.phase_elapsed_ms = 0;
                break;
            }

            s_sched.phase_elapsed_ms += delta_ms;
            if (s_sched.phase_elapsed_ms >= AUTO_VALVE_OPEN_WAIT_MS) {
                uint8_t r = (uint8_t)s_sched.active_row;
                set_pump_hw(true);
                s_sched.slice_active_ms  = 0;
                s_sched.slice_limit_ms   = (uint32_t)s_config.autoSliceSeconds * 1000UL;
                s_sched.next_row         = (uint8_t)((r + 1) % IRRIGATION_ROW_COUNT);
                s_sched.phase            = SCHED_PHASE_RUNNING;
                s_sched.phase_elapsed_ms = 0;

                char start_reason[80];
                snprintf(start_reason, sizeof(start_reason),
                         "AUTO Hang %c bat dau luot (%u s, da tuoi %.4f L)",
                         'A' + r, (unsigned int)s_config.autoSliceSeconds, (float)s_job_cycle_l[r]);
                ec600n_log("[AUTO SCHED] %s\r\n", start_reason);
                emit_event("auto_start", r + 1, false, 0.0f, start_reason);
            }
            break;
        }

        case SCHED_PHASE_RUNNING:
        default:
            break;
    }

    refresh_row_state_Mirror();
}

/* -------------------------------------------------------------------------- */
/* Time & RTC Clock Synchronization                                           */
/* -------------------------------------------------------------------------- */
static void update_rtc_day_baseline(void)
{
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    if (rtc_get_time_date(&sTime, &sDate)) {
        s_last_rtc_valid = true;
        s_last_rtc_year  = sDate.Year;
        s_last_rtc_month = sDate.Month;
        s_last_rtc_date  = sDate.Date;
    }
}

void irrigation_set_rtc_epoch(uint32_t epoch)
{
    if (rtc_set_epoch(epoch, 7)) {
        update_rtc_day_baseline();
        ec600n_log("[IRRIGATION RTC] Hardware RTC synchronized to epoch %lu (UTC+7)\r\n", (unsigned long)epoch);
    }
}

void irrigation_set_rtc_iso(const char *iso_str)
{
    if (rtc_set_iso(iso_str)) {
        update_rtc_day_baseline();
        ec600n_log("[IRRIGATION RTC] Hardware RTC synchronized to ISO: %s\r\n", iso_str);
    }
}

void irrigation_sync_time_from_ec600n(const ec600n_time_t *time)
{
    if (time == NULL) return;
    if (time->year < 2024) {
        ec600n_log("[IRRIGATION RTC] Cellular time not ready yet (year=%u), skipping sync\r\n", time->year);
        return;
    }
    if (rtc_set_datetime(time->year, time->month, time->day,
                         time->hour, time->minute, time->second)) {
        update_rtc_day_baseline();
        ec600n_log("[IRRIGATION RTC] Hardware RTC synchronized to network clock: %04u-%02u-%02u %02u:%02u:%02u\r\n",
                   time->year, time->month, time->day, time->hour, time->minute, time->second);
    }
}

void irrigation_get_iso_timestamp(char *buf, size_t max_len)
{
    rtc_get_iso_str(buf, max_len);
}

void irrigation_get_rtc_time_str(char *buf, size_t max_len)
{
    rtc_get_time_str(buf, max_len);
}

/* -------------------------------------------------------------------------- */
/* Strict JSON Parser Helpers (Section 4.3)                                   */
/* -------------------------------------------------------------------------- */
static const char* skip_ws(const char *p)
{
    while (p && *p && isspace((unsigned char)*p)) p++;
    return p;
}

/* Skips one complete JSON value (string, number, object, array, bool, null) */
static const char* skip_json_value(const char *p)
{
    p = skip_ws(p);
    if (!p || !*p) return NULL;

    if (*p == '\"') {
        p++;
        while (*p) {
            if (*p == '\\') {
                p++;
                if (*p) p++;
                continue;
            }
            if (*p == '\"') return p + 1;
            p++;
        }
        return NULL;
    }
    if (*p == '{' || *p == '[') {
        char open_c = *p;
        char close_c = (open_c == '{') ? '}' : ']';
        int depth = 1;
        p++;
        while (*p && depth > 0) {
            if (*p == '\"') {
                p = skip_json_value(p);
                if (!p) return NULL;
                continue;
            }
            if (*p == open_c) depth++;
            else if (*p == close_c) depth--;
            p++;
        }
        return (depth == 0) ? p : NULL;
    }
    while (*p && !isspace((unsigned char)*p) && *p != ',' && *p != '}' && *p != ']') {
        p++;
    }
    return p;
}

static bool validate_json_envelope(const char *src)
{
    if (!src) return false;
    const char *p = skip_ws(src);
    if (!p || *p != '{') return false;
    const char *end = skip_json_value(p);
    if (!end) return false;
    end = skip_ws(end);
    return (end != NULL && *end == '\0');
}

/* Finds a top-level key in a JSON object `{ ... }`, counting occurrences for duplicate detection */
static const char* json_find_top_key_ex(const char *obj_start, const char *key, uint8_t *count_out)
{
    if (count_out) *count_out = 0;
    if (!obj_start || !key) return NULL;
    const char *p = skip_ws(obj_start);
    if (!p || *p != '{') return NULL;
    p++;

    const char *first_val = NULL;
    uint8_t matches = 0;
    size_t klen = strlen(key);

    while (*p) {
        p = skip_ws(p);
        if (*p == '}') break;
        if (*p == ',') {
            p++;
            p = skip_ws(p);
        }
        if (*p != '\"') return NULL;

        const char *k_start = p + 1;
        const char *k_end = strchr(k_start, '\"');
        if (!k_end) return NULL;
        size_t cur_len = (size_t)(k_end - k_start);

        p = skip_ws(k_end + 1);
        if (*p != ':') return NULL;
        p = skip_ws(p + 1);

        if (cur_len == klen && strncmp(k_start, key, klen) == 0) {
            matches++;
            if (!first_val) first_val = p;
        }

        p = skip_json_value(p);
        if (!p) return NULL;
    }

    if (count_out) *count_out = matches;
    return first_val;
}

static const char* json_find_key(const char *src, const char *key)
{
    uint8_t cnt = 0;
    const char *v = json_find_top_key_ex(src, key, &cnt);
    if (v != NULL && cnt == 1) return v;
    if (cnt > 1) return NULL;

    /* Fallback for simple flat payloads */
    if (!src || !key) return NULL;
    const char *p = src;
    size_t klen = strlen(key);
    while ((p = strstr(p, key)) != NULL) {
        bool left_ok = (p == src) || (*(p - 1) == '\"') || (*(p - 1) == ' ') || (*(p - 1) == '{') || (*(p - 1) == ',');
        if (left_ok) {
            const char *end = p + klen;
            if (*end == '\"') end++;
            while (*end && isspace((unsigned char)*end)) end++;
            if (*end == ':') return end + 1;
        }
        p += klen;
    }
    return NULL;
}

static bool json_parse_string_val(const char *val, char *out, size_t max_len)
{
    val = skip_ws(val);
    if (!val || *val != '\"') return false;
    val++;
    size_t idx = 0;
    while (*val && *val != '\"') {
        if (*val == '\\') return false;
        if (idx + 1 >= max_len) return false;
        out[idx++] = *val++;
    }
    if (*val != '\"') return false;
    const char *after = skip_ws(val + 1);
    if (*after != ',' && *after != '}' && *after != ']' && *after != '\0') return false;
    out[idx] = '\0';
    return (idx > 0);
}

static bool json_parse_string(const char *src, const char *key, char *out, size_t max_len)
{
    const char *val = json_find_key(src, key);
    if (!val) return false;
    return json_parse_string_val(val, out, max_len);
}

static bool parse_strict_long_token(const char *val, long *out, const char **next_out)
{
    val = skip_ws(val);
    if (!val || (!isdigit((unsigned char)*val) && *val != '-')) return false;

    bool neg = false;
    const char *p = val;
    if (*p == '-') {
        neg = true;
        p++;
    }
    if (!isdigit((unsigned char)*p)) return false;

    int64_t acc = 0;
    while (isdigit((unsigned char)*p)) {
        acc = acc * 10 + (*p - '0');
        if (acc > 2147483647LL) return false;
        p++;
    }
    /* Reject float or scientific notation for integer field */
    if (*p == '.' || *p == 'e' || *p == 'E') return false;

    const char *after = skip_ws(p);
    if (*after != ',' && *after != '}' && *after != ']' && *after != '\0') return false;

    *out = neg ? -(long)acc : (long)acc;
    if (next_out) *next_out = after;
    return true;
}

static bool parse_strict_double_token(const char *val, double *out, const char **next_out)
{
    val = skip_ws(val);
    if (!val || (!isdigit((unsigned char)*val) && *val != '-')) return false;

    bool neg = false;
    const char *p = val;
    if (*p == '-') {
        neg = true;
        p++;
    }
    if (!isdigit((unsigned char)*p)) return false;

    double int_part = 0.0;
    while (isdigit((unsigned char)*p)) {
        int_part = int_part * 10.0 + (double)(*p - '0');
        if (int_part > 1e9) return false;
        p++;
    }

    double frac_part = 0.0;
    double div = 1.0;
    if (*p == '.') {
        p++;
        if (!isdigit((unsigned char)*p)) return false;
        while (isdigit((unsigned char)*p)) {
            if (div < 1e9) {
                frac_part = frac_part * 10.0 + (double)(*p - '0');
                div *= 10.0;
            }
            p++;
        }
    }

    if (*p == 'e' || *p == 'E') return false; /* Reject scientific notation in config */

    const char *after = skip_ws(p);
    if (*after != ',' && *after != '}' && *after != ']' && *after != '\0') return false;

    double res = int_part + (frac_part / div);
    if (neg) res = -res;
    if (!isfinite(res)) return false;

    *out = res;
    if (next_out) *next_out = after;
    return true;
}

static bool json_parse_int(const char *src, const char *key, int *out)
{
    const char *val = json_find_key(src, key);
    if (!val) return false;
    long v = 0;
    if (!parse_strict_long_token(val, &v, NULL)) return false;
    *out = (int)v;
    return true;
}

static bool json_parse_uint32(const char *src, const char *key, uint32_t *out)
{
    const char *val = json_find_key(src, key);
    if (!val) return false;
    long v = 0;
    if (!parse_strict_long_token(val, &v, NULL) || v < 0) return false;
    *out = (uint32_t)v;
    return true;
}

static bool parse_strict_bool_val(const char *val, bool *out)
{
    val = skip_ws(val);
    if (!val) return false;
    const char *after = NULL;
    if (strncmp(val, "true", 4) == 0) {
        after = skip_ws(val + 4);
        if (*after == ',' || *after == '}' || *after == ']' || *after == '\0') {
            *out = true;
            return true;
        }
    } else if (strncmp(val, "false", 5) == 0) {
        after = skip_ws(val + 5);
        if (*after == ',' || *after == '}' || *after == ']' || *after == '\0') {
            *out = false;
            return true;
        }
    }
    return false;
}

static bool parse_strict_float_array_val(const char *val, float *arr, uint8_t min_items, uint8_t max_items, uint8_t *count_out)
{
    val = skip_ws(val);
    if (!val || *val != '[') return false;
    const char *p = skip_ws(val + 1);
    uint8_t count = 0;

    while (*p && *p != ']') {
        if (count >= max_items) return false;
        double d = 0.0;
        const char *after = NULL;
        if (!parse_strict_double_token(p, &d, &after)) return false;
        arr[count++] = (float)d;
        p = skip_ws(after);
        if (*p == ',') {
            p = skip_ws(p + 1);
            if (*p == ']') return false; /* Trailing comma not allowed */
        } else if (*p != ']') {
            return false;
        }
    }
    if (*p != ']') return false;
    const char *end = skip_ws(p + 1);
    if (*end != ',' && *end != '}' && *end != '\0') return false;
    if (count < min_items) return false;
    if (count_out) *count_out = count;
    return true;
}

static bool parse_strict_long_array_val(const char *val, long *arr, uint8_t min_items, uint8_t max_items, uint8_t *count_out)
{
    val = skip_ws(val);
    if (!val || *val != '[') return false;
    const char *p = skip_ws(val + 1);
    uint8_t count = 0;

    while (*p && *p != ']') {
        if (count >= max_items) return false;
        long v = 0;
        const char *after = NULL;
        if (!parse_strict_long_token(p, &v, &after)) return false;
        arr[count++] = v;
        p = skip_ws(after);
        if (*p == ',') {
            p = skip_ws(p + 1);
            if (*p == ']') return false;
        } else if (*p != ']') {
            return false;
        }
    }
    if (*p != ']') return false;
    const char *end = skip_ws(p + 1);
    if (*end != ',' && *end != '}' && *end != '\0') return false;
    if (count < min_items) return false;
    if (count_out) *count_out = count;
    return true;
}

/* Parses potDripRateLph: requires strictly all 12 nozzles A-1..C-4, no missing/duplicate/unknown keys */
static bool parse_strict_pot_drip_rates(const char *val, float out_rates[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW])
{
    val = skip_ws(val);
    if (!val || *val != '{') return false;
    const char *p = skip_ws(val + 1);
    uint16_t seen_mask = 0;
    uint8_t total_keys = 0;

    while (*p && *p != '}') {
        if (*p != '\"') return false;
        const char *k_start = p + 1;
        const char *k_end = strchr(k_start, '\"');
        if (!k_end) return false;
        size_t klen = (size_t)(k_end - k_start);

        /* Nozzle key must be exactly 3 chars: [A-C]-[1-4] */
        if (klen != 3 || k_start[1] != '-') return false;
        int r = -1;
        if (k_start[0] == 'A') r = 0;
        else if (k_start[0] == 'B') r = 1;
        else if (k_start[0] == 'C') r = 2;
        else return false;

        int j = (int)k_start[2] - '1';
        if (j < 0 || j >= IRRIGATION_POTS_PER_ROW) return false;

        uint16_t bit = (uint16_t)(1U << (r * IRRIGATION_POTS_PER_ROW + j));
        if ((seen_mask & bit) != 0) {
            return false; /* Duplicate nozzle key */
        }
        seen_mask |= bit;
        total_keys++;

        p = skip_ws(k_end + 1);
        if (*p != ':') return false;
        p = skip_ws(p + 1);

        double rate = 0.0;
        const char *after = NULL;
        if (!parse_strict_double_token(p, &rate, &after)) return false;
        if (rate < (double)POT_DRIP_MIN_LPH || rate > (double)POT_DRIP_MAX_LPH) return false;

        out_rates[r][j] = (float)rate;

        p = skip_ws(after);
        if (*p == ',') {
            p = skip_ws(p + 1);
            if (*p == '}') return false; /* Trailing comma */
        } else if (*p != '}') {
            return false;
        }
    }

    if (*p != '}') return false;
    const char *end = skip_ws(p + 1);
    if (*end != ',' && *end != '}' && *end != '\0') return false;

    return (total_keys == 12 && seen_mask == 0x0FFFU);
}

/* Parses scheduleSlots array ["06:00", "17:00", ...] (1..24 items) */
static bool parse_strict_schedule_slots(const char *val,
                                        uint8_t *count_out,
                                        uint8_t hours_out[IRRIGATION_MAX_SCHEDULE_SLOTS],
                                        uint8_t mins_out[IRRIGATION_MAX_SCHEDULE_SLOTS])
{
    val = skip_ws(val);
    if (!val || *val != '[') return false;
    const char *p = skip_ws(val + 1);
    uint8_t count = 0;

    while (*p && *p != ']') {
        if (count >= IRRIGATION_MAX_SCHEDULE_SLOTS) return false;
        if (*p != '\"') return false;
        const char *s_start = p + 1;
        const char *s_end = strchr(s_start, '\"');
        if (!s_end) return false;
        size_t slen = (size_t)(s_end - s_start);
        if (slen != 5 || s_start[2] != ':' ||
            !isdigit((unsigned char)s_start[0]) || !isdigit((unsigned char)s_start[1]) ||
            !isdigit((unsigned char)s_start[3]) || !isdigit((unsigned char)s_start[4])) {
            return false;
        }
        uint8_t hh = (uint8_t)((s_start[0] - '0') * 10 + (s_start[1] - '0'));
        uint8_t mm = (uint8_t)((s_start[3] - '0') * 10 + (s_start[4] - '0'));
        if (hh > 23 || mm > 59) return false;

        /* Reject duplicate schedule slots */
        for (uint8_t i = 0; i < count; i++) {
            if (hours_out[i] == hh && mins_out[i] == mm) return false;
        }
        hours_out[count] = hh;
        mins_out[count]  = mm;
        count++;

        p = skip_ws(s_end + 1);
        if (*p == ',') {
            p = skip_ws(p + 1);
            if (*p == ']') return false;
        } else if (*p != ']') {
            return false;
        }
    }
    if (*p != ']' || count < 1) return false;
    *count_out = count;
    return true;
}

static bool config_content_equal(const irrigation_config_t *a, const irrigation_config_t *b)
{
    if (a->scheduleCount != b->scheduleCount) return false;
    for (uint8_t i = 0; i < a->scheduleCount; i++) {
        if (a->scheduleHour[i] != b->scheduleHour[i] ||
            a->scheduleMinute[i] != b->scheduleMinute[i]) return false;
    }
    if (strcmp(a->row1Mode, b->row1Mode) != 0) return false;
    if (a->row1DurationSec != b->row1DurationSec) return false;
    if (a->autoSliceSeconds != b->autoSliceSeconds) return false;
    if (a->floatLowLevel != b->floatLowLevel) return false;
    if (a->noFlowDelaySec != b->noFlowDelaySec) return false;
    if (a->dripCalibrated != b->dripCalibrated) return false;

    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        if (fabsf(a->targetL[r] - b->targetL[r]) > 1e-5f) return false;
        if (a->maxSeconds[r] != b->maxSeconds[r]) return false;
        if (a->flowCalPulsesPerL[r] != b->flowCalPulsesPerL[r]) return false;
        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
            if (fabsf(a->potDripRateLph[r][j] - b->potDripRateLph[r][j]) > 1e-5f) return false;
        }
    }
    for (uint8_t i = 0; i < 2; i++) {
        if (fabsf(a->low[i] - b->low[i]) > 1e-5f) return false;
        if (fabsf(a->high[i] - b->high[i]) > 1e-5f) return false;
        if (a->soakSeconds[i] != b->soakSeconds[i]) return false;
    }
    if (fabsf(a->vpdHot - b->vpdHot) > 1e-5f) return false;
    if (fabsf(a->vpdThresholdBoost - b->vpdThresholdBoost) > 1e-5f) return false;
    if (fabsf(a->vpdVolumeBoost - b->vpdVolumeBoost) > 1e-5f) return false;
    for (uint8_t i = 0; i < IRRIGATION_SOIL_SENSOR_COUNT; i++) {
        if (a->soilDry[i] != b->soilDry[i] || a->soilWet[i] != b->soilWet[i]) return false;
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* MQTT /command Handler (README_FIRMWARE_MQTT.md Section 5 & Section 6)      */
/* -------------------------------------------------------------------------- */
bool irrigation_handle_command(const char *json_cmd, irrigation_event_info_t *event_out)
{
    if (json_cmd == NULL || !validate_json_envelope(json_cmd)) return false;

    char action[32] = {0};
    if (!json_parse_string(json_cmd, "action", action, sizeof(action))) {
        ec600n_log("[IRRIGATION] Received command without valid 'action' key: %s\r\n", json_cmd);
        return false;
    }

    ec600n_log("[IRRIGATION CMD] Action: '%s'\r\n", action);

    if (event_out) {
        memset(event_out, 0, sizeof(irrigation_event_info_t));
    }

    int row = 0;
    bool has_row = json_parse_int(json_cmd, "row", &row);

    /* Reject manual valve/pump commands while in AUTO mode (Section 6) */
    if (strcmp(s_system.control_mode, "auto") == 0 &&
        (strcmp(action, "start") == 0 || strcmp(action, "stop") == 0 ||
         strcmp(action, "pump_on") == 0 || strcmp(action, "pump_off") == 0)) {
        ec600n_log("[IRRIGATION SAFETY] Rejecting manual command '%s' while in AUTO mode!\r\n", action);
        if (event_out) {
            strncpy(event_out->type, "command_rejected", sizeof(event_out->type) - 1);
            event_out->row = (has_row && row >= 1 && row <= 3) ? (uint8_t)row : 0;
            strncpy(event_out->reason, "Dang o che do AUTO, vui long chuyen sang MANUAL truoc",
                    sizeof(event_out->reason) - 1);
            event_out->has_reason = true;
        }
        return false;
    }

    /* 1. action: "start" (row 1, 2, 3) */
    if (strcmp(action, "start") == 0) {
        if (!has_row || row < 1 || row > 3) return false;
        if (!s_system.tank_ok) {
            ec600n_log("[IRRIGATION SAFETY] Bon can -> Tu choi mo van %d!\r\n", row);
            if (event_out) {
                strncpy(event_out->type, "tank_empty", sizeof(event_out->type) - 1);
                event_out->row = 0;
                strncpy(event_out->reason, "Bon dang can -> Tu choi mo van", sizeof(event_out->reason) - 1);
                event_out->has_reason = true;
            }
            return true;
        }

        s_system.rows[row - 1].mode = ROW_MODE_MANUAL;
        irrigation_set_row_valve((uint8_t)row, true);

        if (event_out) {
            strncpy(event_out->type, "manual_start", sizeof(event_out->type) - 1);
            event_out->row = (uint8_t)row;
        }
        return true;
    }

    /* 2. action: "stop" (row 1, 2, 3) */
    else if (strcmp(action, "stop") == 0) {
        if (!has_row || row < 1 || row > 3) return false;
        s_system.rows[row - 1].mode = ROW_MODE_IDLE;
        irrigation_set_row_valve((uint8_t)row, false);

        if (event_out) {
            strncpy(event_out->type, "manual_stop", sizeof(event_out->type) - 1);
            event_out->row = (uint8_t)row;
        }
        return true;
    }

    /* 3. action: "pump_on" */
    else if (strcmp(action, "pump_on") == 0) {
        if (!s_system.tank_ok) {
            ec600n_log("[IRRIGATION SAFETY] Bon can -> Tu choi bat bom!\r\n");
            if (event_out) {
                strncpy(event_out->type, "tank_empty", sizeof(event_out->type) - 1);
                event_out->row = 0;
                strncpy(event_out->reason, "Bon dang can -> Tu choi bat bom", sizeof(event_out->reason) - 1);
                event_out->has_reason = true;
            }
            return true;
        }

        bool any_valve = (s_system.rows[0].valve || s_system.rows[1].valve || s_system.rows[2].valve);
        if (!any_valve) {
            ec600n_log("[IRRIGATION SAFETY] Ca 3 van deu dong -> Tu choi bat bom (Safety Interlock)!\r\n");
            if (event_out) {
                strncpy(event_out->type, "ERROR_NO_FLOW", sizeof(event_out->type) - 1);
                event_out->row = 0;
                strncpy(event_out->reason, "Tu choi bat bom: Khong co van nao mo (Safety Interlock)", sizeof(event_out->reason) - 1);
                event_out->has_reason = true;
            }
            return true;
        }

        irrigation_set_pump(true);
        if (event_out) {
            strncpy(event_out->type, "pump_on", sizeof(event_out->type) - 1);
            event_out->row = 0;
        }
        return true;
    }

    /* 4. action: "pump_off" */
    else if (strcmp(action, "pump_off") == 0) {
        irrigation_set_pump(false);
        if (event_out) {
            strncpy(event_out->type, "pump_off", sizeof(event_out->type) - 1);
            event_out->row = 0;
        }
        return true;
    }

    /* 5. action: "set_mode" ("auto" | "manual") */
    else if (strcmp(action, "set_mode") == 0) {
        char next_mode[16] = {0};
        if (!json_parse_string(json_cmd, "mode", next_mode, sizeof(next_mode))) return false;
        if (strcmp(next_mode, "auto") != 0 && strcmp(next_mode, "manual") != 0) return false;

        irrigation_set_control_mode(next_mode);

        if (event_out) {
            if (strcmp(next_mode, "auto") == 0) {
                strncpy(event_out->type, "mode_auto", sizeof(event_out->type) - 1);
            } else {
                strncpy(event_out->type, "mode_manual", sizeof(event_out->type) - 1);
            }
            event_out->row = 0;
        }
        return true;
    }

    /* 6. action: "estop" */
    else if (strcmp(action, "estop") == 0) {
        irrigation_emergency_stop();
        if (event_out) {
            strncpy(event_out->type, "manual_stop", sizeof(event_out->type) - 1);
            event_out->row = 0;
            strncpy(event_out->reason, "Dung khan cap E-STOP", sizeof(event_out->reason) - 1);
            event_out->has_reason = true;
        }
        return true;
    }

    /* 7. action: "clear_fault" */
    else if (strcmp(action, "clear_fault") == 0) {
        irrigation_clear_fault();
        if (event_out) {
            strncpy(event_out->type, "fault_cleared", sizeof(event_out->type) - 1);
            event_out->row = 0;
        }
        return true;
    }

    /* 8. action: "reset_water" (Resets daily_l without clearing active batch cycle_l/active_ms) */
    else if (strcmp(action, "reset_water") == 0) {
        uint8_t r = (has_row && row >= 1 && row <= 3) ? (uint8_t)row : 0;
        irrigation_reset_daily_water(r);
        if (event_out) {
            strncpy(event_out->type, "reset_water", sizeof(event_out->type) - 1);
            event_out->row = r;
            strncpy(event_out->reason, "Da reset bo dem nuoc ngay", sizeof(event_out->reason) - 1);
            event_out->has_reason = true;
        }
        return true;
    }

    /* 9. action: "sync_rtc" */
    else if (strcmp(action, "sync_rtc") == 0) {
        uint32_t epoch_val = 0;
        bool synced = false;
        if (json_parse_uint32(json_cmd, "epoch", &epoch_val) && epoch_val > 1000000000UL) {
            irrigation_set_rtc_epoch(epoch_val);
            synced = true;
        }
        char iso[64] = {0};
        if (json_parse_string(json_cmd, "iso", iso, sizeof(iso))) {
            if (!synced) irrigation_set_rtc_iso(iso);
            synced = true;
        }
        if (!synced) return false;

        if (event_out) {
            strncpy(event_out->type, "sync_rtc", sizeof(event_out->type) - 1);
            event_out->row = 0;
            strncpy(event_out->reason, "Dong bo gio tu backend", sizeof(event_out->reason) - 1);
            event_out->has_reason = true;
        }
        return true;
    }

    return false;
}

/* -------------------------------------------------------------------------- */
/* MQTT /config Handler (Atomic Staging, Validation & Flash Persistence)      */
/* -------------------------------------------------------------------------- */
bool irrigation_handle_config(const char *json_cfg)
{
    if (json_cfg == NULL || !validate_json_envelope(json_cfg)) {
        ec600n_log("[IRRIGATION CFG] Rejected: malformed JSON envelope\r\n");
        return false;
    }

    /* Copy current valid config into static staging buffer */
    s_staging_cfg = s_config;

    uint8_t cnt = 0;
    const char *val = NULL;

    /* 1. Schedule slots: scheduleSlots OR scheduleHour + scheduleMinute */
    const char *val_slots = json_find_top_key_ex(json_cfg, "scheduleSlots", &cnt);
    if (cnt > 1) return false;
    if (val_slots != NULL) {
        if (!parse_strict_schedule_slots(val_slots,
                                         &s_staging_cfg.scheduleCount,
                                         s_staging_cfg.scheduleHour,
                                         s_staging_cfg.scheduleMinute)) {
            ec600n_log("[IRRIGATION CFG] Rejected: invalid scheduleSlots\r\n");
            return false;
        }
    }

    const char *val_sh = json_find_top_key_ex(json_cfg, "scheduleHour", &cnt);
    if (cnt > 1) return false;
    const char *val_sm = json_find_top_key_ex(json_cfg, "scheduleMinute", &cnt);
    if (cnt > 1) return false;

    if (val_sh != NULL || val_sm != NULL) {
        if (val_sh == NULL || val_sm == NULL) {
            ec600n_log("[IRRIGATION CFG] Rejected: scheduleHour and scheduleMinute must be provided together\r\n");
            return false;
        }
        long hours[IRRIGATION_MAX_SCHEDULE_SLOTS];
        long mins[IRRIGATION_MAX_SCHEDULE_SLOTS];
        uint8_t nh = 0, nm = 0;
        if (!parse_strict_long_array_val(val_sh, hours, 1, IRRIGATION_MAX_SCHEDULE_SLOTS, &nh) ||
            !parse_strict_long_array_val(val_sm, mins, 1, IRRIGATION_MAX_SCHEDULE_SLOTS, &nm) ||
            nh != nm) {
            ec600n_log("[IRRIGATION CFG] Rejected: invalid scheduleHour/scheduleMinute arrays\r\n");
            return false;
        }
        for (uint8_t i = 0; i < nh; i++) {
            if (hours[i] < 0 || hours[i] > 23 || mins[i] < 0 || mins[i] > 59) return false;
            s_staging_cfg.scheduleHour[i]   = (uint8_t)hours[i];
            s_staging_cfg.scheduleMinute[i] = (uint8_t)mins[i];
        }
        s_staging_cfg.scheduleCount = nh;
    }

    /* 2. row1Mode */
    val = json_find_top_key_ex(json_cfg, "row1Mode", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        char mode_buf[16] = {0};
        if (!json_parse_string_val(val, mode_buf, sizeof(mode_buf))) return false;
        if (strcmp(mode_buf, "volume") != 0 && strcmp(mode_buf, "duration") != 0) return false;
        snprintf(s_staging_cfg.row1Mode, sizeof(s_staging_cfg.row1Mode), "%s", mode_buf);
    }

    /* 3. row1DurationSec */
    val = json_find_top_key_ex(json_cfg, "row1DurationSec", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long dur = 0;
        if (!parse_strict_long_token(val, &dur, NULL) || dur < 1 || dur > 65535) return false;
        s_staging_cfg.row1DurationSec = (uint16_t)dur;
    }

    /* 4. autoSliceSeconds */
    val = json_find_top_key_ex(json_cfg, "autoSliceSeconds", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long slice_s = 0;
        if (!parse_strict_long_token(val, &slice_s, NULL) ||
            slice_s < (long)AUTO_SLICE_MIN_SEC || slice_s > (long)AUTO_SLICE_MAX_SEC) {
            ec600n_log("[IRRIGATION CFG] Rejected: autoSliceSeconds out of range [60..3600]\r\n");
            return false;
        }
        s_staging_cfg.autoSliceSeconds = (uint16_t)slice_s;
    }

    /* 5. potDripRateLph (12 nozzles A-1..C-4) */
    val = json_find_top_key_ex(json_cfg, "potDripRateLph", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        if (!parse_strict_pot_drip_rates(val, s_staging_cfg.potDripRateLph)) {
            ec600n_log("[IRRIGATION CFG] Rejected: invalid potDripRateLph (must have exact 12 nozzles in [0.1..20.0])\r\n");
            return false;
        }
        s_staging_cfg.dripCalibrated = true;
    }

    /* 6. targetL */
    val = json_find_top_key_ex(json_cfg, "targetL", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        float arr[3];
        if (!parse_strict_float_array_val(val, arr, 3, 3, NULL)) return false;
        for (uint8_t i = 0; i < 3; i++) {
            if (!isfinite(arr[i]) || arr[i] <= 0.0f || arr[i] > 1000.0f) return false;
            s_staging_cfg.targetL[i] = arr[i];
        }
    }

    /* 7. maxSeconds */
    val = json_find_top_key_ex(json_cfg, "maxSeconds", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long arr[3];
        if (!parse_strict_long_array_val(val, arr, 3, 3, NULL)) return false;
        for (uint8_t i = 0; i < 3; i++) {
            if (arr[i] < 0 || arr[i] > 65535) return false;
            s_staging_cfg.maxSeconds[i] = (uint16_t)arr[i];
        }
    }

    /* 8. low & high moisture thresholds */
    val = json_find_top_key_ex(json_cfg, "low", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        float arr[2];
        if (!parse_strict_float_array_val(val, arr, 2, 2, NULL)) return false;
        for (uint8_t i = 0; i < 2; i++) {
            if (!isfinite(arr[i]) || arr[i] < 0.0f || arr[i] > 100.0f) return false;
            s_staging_cfg.low[i] = arr[i];
        }
    }

    val = json_find_top_key_ex(json_cfg, "high", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        float arr[2];
        if (!parse_strict_float_array_val(val, arr, 2, 2, NULL)) return false;
        for (uint8_t i = 0; i < 2; i++) {
            if (!isfinite(arr[i]) || arr[i] < 0.0f || arr[i] > 100.0f) return false;
            s_staging_cfg.high[i] = arr[i];
        }
    }

    for (uint8_t i = 0; i < 2; i++) {
        if (s_staging_cfg.low[i] >= s_staging_cfg.high[i]) {
            ec600n_log("[IRRIGATION CFG] Rejected: low[%u] >= high[%u]\r\n", i, i);
            return false;
        }
    }

    /* 9. soakSeconds */
    val = json_find_top_key_ex(json_cfg, "soakSeconds", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long arr[2];
        if (!parse_strict_long_array_val(val, arr, 2, 2, NULL)) return false;
        for (uint8_t i = 0; i < 2; i++) {
            if (arr[i] < 0 || arr[i] > 65535) return false;
            s_staging_cfg.soakSeconds[i] = (uint16_t)arr[i];
        }
    }

    /* 10. VPD parameters */
    val = json_find_top_key_ex(json_cfg, "vpdHot", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        double d = 0.0;
        if (!parse_strict_double_token(val, &d, NULL) || d < 0.1 || d > 10.0) return false;
        s_staging_cfg.vpdHot = (float)d;
    }

    val = json_find_top_key_ex(json_cfg, "vpdThresholdBoost", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        double d = 0.0;
        if (!parse_strict_double_token(val, &d, NULL) || d < 0.0 || d > 50.0) return false;
        s_staging_cfg.vpdThresholdBoost = (float)d;
    }

    val = json_find_top_key_ex(json_cfg, "vpdVolumeBoost", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        double d = 0.0;
        if (!parse_strict_double_token(val, &d, NULL) || d < 0.0 || d > 5.0) return false;
        s_staging_cfg.vpdVolumeBoost = (float)d;
    }

    /* 11. soilDry & soilWet */
    val = json_find_top_key_ex(json_cfg, "soilDry", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long arr[4];
        if (!parse_strict_long_array_val(val, arr, 4, 4, NULL)) return false;
        for (uint8_t i = 0; i < 4; i++) {
            if (arr[i] < 100 || arr[i] > 4095) return false;
            s_staging_cfg.soilDry[i] = (uint16_t)arr[i];
        }
    }

    val = json_find_top_key_ex(json_cfg, "soilWet", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long arr[4];
        if (!parse_strict_long_array_val(val, arr, 4, 4, NULL)) return false;
        for (uint8_t i = 0; i < 4; i++) {
            if (arr[i] < 50 || arr[i] > 4095) return false;
            s_staging_cfg.soilWet[i] = (uint16_t)arr[i];
        }
    }

    for (uint8_t i = 0; i < 4; i++) {
        if (s_staging_cfg.soilDry[i] <= s_staging_cfg.soilWet[i] + 50U) {
            ec600n_log("[IRRIGATION CFG] Rejected: soilDry[%u] <= soilWet[%u]\r\n", i, i);
            return false;
        }
    }

    /* 12. floatLowLevel, flowCalPulsesPerL, noFlowDelaySec */
    val = json_find_top_key_ex(json_cfg, "floatLowLevel", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        bool b = true;
        if (!parse_strict_bool_val(val, &b)) return false;
        s_staging_cfg.floatLowLevel = b;
    }

    val = json_find_top_key_ex(json_cfg, "flowCalPulsesPerL", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long arr[3];
        if (!parse_strict_long_array_val(val, arr, 3, 3, NULL)) return false;
        for (uint8_t i = 0; i < 3; i++) {
            if (arr[i] < 1 || arr[i] > 65535) return false;
            s_staging_cfg.flowCalPulsesPerL[i] = (uint16_t)arr[i];
        }
    }

    val = json_find_top_key_ex(json_cfg, "noFlowDelaySec", &cnt);
    if (cnt > 1) return false;
    if (val != NULL) {
        long v = 0;
        if (!parse_strict_long_token(val, &v, NULL) || v < 0 || v > 3600) return false;
        s_staging_cfg.noFlowDelaySec = (uint16_t)v;
    }

    if (!validate_config_struct(&s_staging_cfg)) {
        return false;
    }

    /* Check if incoming config is identical to active config (e.g. duplicate MQTT retain) */
    if (config_content_equal(&s_config, &s_staging_cfg)) {
        ec600n_log("[IRRIGATION CFG] Duplicate retain config ignored (ver=%lu unchanged)\r\n",
                   (unsigned long)s_config.configVersion);
        return true;
    }

    /* Commit validated staging config atomically */
    s_staging_cfg.configVersion = s_config.configVersion + 1U;
    s_config = s_staging_cfg;
    for (uint8_t i = 0; i < IRRIGATION_ROW_COUNT; i++) {
        s_uncalib_reported[i] = false;
    }

    /* Update slice_limit_ms only when scheduler is IDLE; if mid-slice, apply on NEXT slice! */
    if (s_sched.phase == SCHED_PHASE_IDLE && s_sched.active_row < 0) {
        s_sched.slice_limit_ms = (uint32_t)s_config.autoSliceSeconds * 1000UL;
    }

    refresh_row_state_Mirror();
    (void)irrigation_save_config_to_flash();

    ec600n_log("[IRRIGATION CFG] Applied config ver=%lu (slice=%u s, saved=%s)\r\n",
               (unsigned long)s_config.configVersion,
               (unsigned int)s_config.autoSliceSeconds,
               s_config_saved_in_flash ? "YES" : "DEFERRED/NO");
    return true;
}

/* -------------------------------------------------------------------------- */
/* MQTT /data Telemetry Formatter (4-decimal precision for liters & flow)     */
/* -------------------------------------------------------------------------- */
static void fmt_f1(char *out, size_t out_len, float v)
{
    if (!isfinite(v) || v < 0.0f) v = 0.0f;
    int32_t scaled = (int32_t)(v * 10.0f + 0.5f);
    snprintf(out, out_len, "%ld.%01ld", (long)(scaled / 10), (long)(scaled % 10));
}

static void fmt_f2(char *out, size_t out_len, float v)
{
    if (!isfinite(v) || v < 0.0f) v = 0.0f;
    int32_t scaled = (int32_t)(v * 100.0f + 0.5f);
    snprintf(out, out_len, "%ld.%02ld", (long)(scaled / 100), (long)(scaled % 100));
}

static void fmt_f4(char *out, size_t out_len, float v)
{
    if (!isfinite(v) || v < 0.0f) v = 0.0f;
    int64_t scaled = (int64_t)((double)v * 10000.0 + 0.5);
    int32_t int_part = (int32_t)(scaled / 10000LL);
    int32_t frac_part = (int32_t)(scaled % 10000LL);
    snprintf(out, out_len, "%ld.%04ld", (long)int_part, (long)frac_part);
}

uint16_t irrigation_build_telemetry_json(char *buf,
                                        uint16_t max_len,
                                        const float soil_pct[4],
                                        float temp_c,
                                        float rh_pct,
                                        int16_t rssi_dbm)
{
    if (buf == NULL || max_len == 0) return 0;

    refresh_row_state_Mirror();
    s_system.seq++;
    s_system.rssi_dbm = rssi_dbm;

    static char iso_time[40];
    static char rtc_time[16];
    static char str_s0[16], str_s1[16], str_s2[16], str_s3[16];
    static char str_temp[16], str_rh[16], str_vpd[16];
    static char str_d[3][20], str_f[3][20], str_c[3][20];
    static char str_drip[12][12];

    irrigation_get_iso_timestamp(iso_time, sizeof(iso_time));
    irrigation_get_rtc_time_str(rtc_time, sizeof(rtc_time));

    float vpd = irrigation_calc_vpd(temp_c, rh_pct);

    float s0 = soil_pct ? soil_pct[0] : 42.5f;
    float s1 = soil_pct ? soil_pct[1] : 44.0f;
    float s2 = soil_pct ? soil_pct[2] : 46.2f;
    float s3 = soil_pct ? soil_pct[3] : 48.1f;

    fmt_f1(str_s0, sizeof(str_s0), s0);
    fmt_f1(str_s1, sizeof(str_s1), s1);
    fmt_f1(str_s2, sizeof(str_s2), s2);
    fmt_f1(str_s3, sizeof(str_s3), s3);

    fmt_f1(str_temp, sizeof(str_temp), temp_c);
    fmt_f1(str_rh, sizeof(str_rh), rh_pct);
    fmt_f2(str_vpd, sizeof(str_vpd), vpd);

    for (uint8_t r = 0; r < IRRIGATION_ROW_COUNT; r++) {
        fmt_f4(str_d[r], sizeof(str_d[r]), s_system.rows[r].daily_l);
        fmt_f4(str_f[r], sizeof(str_f[r]), s_system.rows[r].flow_lpm);
        fmt_f4(str_c[r], sizeof(str_c[r]), s_system.rows[r].cycle_l);
        for (uint8_t j = 0; j < IRRIGATION_POTS_PER_ROW; j++) {
            fmt_f2(str_drip[r * 4 + j], sizeof(str_drip[0]), s_config.potDripRateLph[r][j]);
        }
    }

    uint32_t slice_rem_s = 0;
    if (s_sched.phase == SCHED_PHASE_RUNNING && s_sched.slice_limit_ms > s_sched.slice_active_ms) {
        slice_rem_s = (s_sched.slice_limit_ms - s_sched.slice_active_ms + 999UL) / 1000UL;
    }
    bool all_cal_ok = (irrigation_is_row_calibrated(1) &&
                       irrigation_is_row_calibrated(2) &&
                       irrigation_is_row_calibrated(3));

    int len = snprintf(buf, max_len,
        "{"
        "\"device_id\":\"%s\","
        "\"seq\":%lu,"
        "\"recorded_at\":\"%s\","
        "\"soil_pct\":[%s,%s,%s,%s],"
        "\"temp_c\":%s,"
        "\"rh_pct\":%s,"
        "\"vpd_kpa\":%s,"
        "\"tank_ok\":%s,"
        "\"pump_on\":%s,"
        "\"control_mode\":\"%s\","
        "\"rssi_dbm\":%d,"
        "\"rtc_time\":\"%s\","
        "\"slice_sec\":%u,"
        "\"slice_rem_s\":%lu,"
        "\"active_row\":%d,"
        "\"cfg_ver\":%lu,"
        "\"cfg_saved\":%s,"
        "\"calib_ok\":%s,"
        "\"drip_lph\":[%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s],"
        "\"rows\":["
        "{\"id\":1,\"valve\":%s,\"daily_l\":%s,\"flow_lpm\":%s,\"mode\":\"%s\",\"pending\":%s,\"cycle_l\":%s,\"active_s\":%lu},"
        "{\"id\":2,\"valve\":%s,\"daily_l\":%s,\"flow_lpm\":%s,\"mode\":\"%s\",\"pending\":%s,\"cycle_l\":%s,\"active_s\":%lu},"
        "{\"id\":3,\"valve\":%s,\"daily_l\":%s,\"flow_lpm\":%s,\"mode\":\"%s\",\"pending\":%s,\"cycle_l\":%s,\"active_s\":%lu}"
        "]"
        "}",
        s_system.device_id,
        (unsigned long)s_system.seq,
        iso_time,
        str_s0, str_s1, str_s2, str_s3,
        str_temp,
        str_rh,
        str_vpd,
        s_system.tank_ok ? "true" : "false",
        s_system.pump ? "true" : "false",
        s_system.control_mode,
        rssi_dbm,
        rtc_time,
        (unsigned int)s_config.autoSliceSeconds,
        (unsigned long)slice_rem_s,
        (s_sched.active_row >= 0) ? (int)(s_sched.active_row + 1) : 0,
        (unsigned long)s_config.configVersion,
        s_config_saved_in_flash ? "true" : "false",
        all_cal_ok ? "true" : "false",
        str_drip[0], str_drip[1], str_drip[2], str_drip[3],
        str_drip[4], str_drip[5], str_drip[6], str_drip[7],
        str_drip[8], str_drip[9], str_drip[10], str_drip[11],
        s_system.rows[0].valve ? "true" : "false", str_d[0], str_f[0], row_mode_to_string(s_system.rows[0].mode),
        s_system.rows[0].pending ? "true" : "false", str_c[0], (unsigned long)s_system.rows[0].active_sec,
        s_system.rows[1].valve ? "true" : "false", str_d[1], str_f[1], row_mode_to_string(s_system.rows[1].mode),
        s_system.rows[1].pending ? "true" : "false", str_c[1], (unsigned long)s_system.rows[1].active_sec,
        s_system.rows[2].valve ? "true" : "false", str_d[2], str_f[2], row_mode_to_string(s_system.rows[2].mode),
        s_system.rows[2].pending ? "true" : "false", str_c[2], (unsigned long)s_system.rows[2].active_sec
    );

    return (len > 0 && len < max_len) ? (uint16_t)len : 0;
}

/* -------------------------------------------------------------------------- */
/* MQTT /events Formatter (README_FIRMWARE_MQTT.md Section 8)                  */
/* -------------------------------------------------------------------------- */
uint16_t irrigation_build_event_json(char *buf,
                                     uint16_t max_len,
                                     const irrigation_event_info_t *event)
{
    if (buf == NULL || max_len == 0 || event == NULL) return 0;

    char iso_time[40] = {0};
    irrigation_get_iso_timestamp(iso_time, sizeof(iso_time));

    int len = 0;
    char str_liters[20];
    if (event->has_liters) {
        fmt_f4(str_liters, sizeof(str_liters), event->liters);
    }

    if (event->has_reason) {
        if (event->has_liters) {
            len = snprintf(buf, max_len,
                "{\"device_id\":\"%s\",\"recorded_at\":\"%s\",\"row\":%u,\"type\":\"%s\",\"liters\":%s,\"detail\":{\"reason\":\"%s\"}}",
                s_system.device_id, iso_time, (unsigned int)event->row, event->type, str_liters, event->reason);
        } else {
            len = snprintf(buf, max_len,
                "{\"device_id\":\"%s\",\"recorded_at\":\"%s\",\"row\":%u,\"type\":\"%s\",\"liters\":null,\"detail\":{\"reason\":\"%s\"}}",
                s_system.device_id, iso_time, (unsigned int)event->row, event->type, event->reason);
        }
    } else {
        if (event->has_liters) {
            len = snprintf(buf, max_len,
                "{\"device_id\":\"%s\",\"recorded_at\":\"%s\",\"row\":%u,\"type\":\"%s\",\"liters\":%s}",
                s_system.device_id, iso_time, (unsigned int)event->row, event->type, str_liters);
        } else {
            len = snprintf(buf, max_len,
                "{\"device_id\":\"%s\",\"recorded_at\":\"%s\",\"row\":%u,\"type\":\"%s\",\"liters\":null}",
                s_system.device_id, iso_time, (unsigned int)event->row, event->type);
        }
    }

    return (len > 0 && len < max_len) ? (uint16_t)len : 0;
}

/* -------------------------------------------------------------------------- */
/* Legacy Compatibility: REST API Payload Processor                            */
/* -------------------------------------------------------------------------- */
irrigation_status_t irrigation_process_rest_payload(const char *payload,
                                                    char *json_resp_out,
                                                    uint16_t max_resp_len)
{
    if (payload == NULL) return IRRIGATION_ERR_PARAM;

    if (strstr(payload, "\"action\"") != NULL) {
        irrigation_event_info_t ev;
        if (irrigation_handle_command(payload, &ev)) {
            if (json_resp_out && max_resp_len > 0) {
                snprintf(json_resp_out, max_resp_len, "{\"status\":\"ok\",\"action_executed\":true}");
            }
            return IRRIGATION_OK;
        }
        return IRRIGATION_ERR_PARAM;
    }

    if (strcmp(s_system.control_mode, "auto") == 0) {
        if (json_resp_out && max_resp_len > 0) {
            snprintf(json_resp_out, max_resp_len,
                     "{\"status\":\"error\",\"error\":\"Manual override denied in AUTO mode\"}");
        }
        return IRRIGATION_ERR_PARAM;
    }

    irrigation_state_t target;
    irrigation_get_state(&target);

    int pump_v = -1, v1_v = -1, v2_v = -1, v3_v = -1;
    if (json_parse_int(payload, "pump", &pump_v)) target.pump = (pump_v != 0);
    if (json_parse_int(payload, "valve1", &v1_v)) target.valve1 = (v1_v != 0);
    if (json_parse_int(payload, "valve2", &v2_v)) target.valve2 = (v1_v != -1 ? (v2_v != 0) : target.valve2);
    if (json_parse_int(payload, "valve2", &v2_v)) target.valve2 = (v2_v != 0);
    if (json_parse_int(payload, "valve3", &v3_v)) target.valve3 = (v3_v != 0);

    irrigation_state_t actual;
    irrigation_status_t st = irrigation_apply_state(&target, &actual);

    if (json_resp_out && max_resp_len > 0) {
        uint8_t open_count = irrigation_get_open_valves_count(actual.valve1, actual.valve2, actual.valve3);
        if (st == IRRIGATION_WARN_INTERLOCK_TRIPPED) {
            snprintf(json_resp_out, max_resp_len,
                     "{\"status\":\"warning\",\"error\":\"Safety Interlock: Pump denied because 0 valves are open\","
                     "\"pump\":%d,\"valve1\":%d,\"valve2\":%d,\"valve3\":%d,\"open_valves\":%d}",
                     actual.pump ? 1 : 0, actual.valve1 ? 1 : 0, actual.valve2 ? 1 : 0, actual.valve3 ? 1 : 0,
                     open_count);
        } else {
            snprintf(json_resp_out, max_resp_len,
                     "{\"status\":\"ok\",\"pump\":%d,\"valve1\":%d,\"valve2\":%d,\"valve3\":%d,\"open_valves\":%d}",
                     actual.pump ? 1 : 0, actual.valve1 ? 1 : 0, actual.valve2 ? 1 : 0, actual.valve3 ? 1 : 0,
                     open_count);
        }
    }
    return st;
}

irrigation_status_t irrigation_poll_backend_api(ec600n_device_t *dev,
                                                const char *backend_url,
                                                char *resp_buf,
                                                uint16_t resp_max_len)
{
    static char s_http_resp[512];
    if (dev == NULL || backend_url == NULL) return IRRIGATION_ERR_PARAM;

    char *buf = resp_buf ? resp_buf : s_http_resp;
    uint16_t max_len = resp_buf ? resp_max_len : sizeof(s_http_resp);

    ec600n_log("[IRRIGATION] Polling backend: %s\r\n", backend_url);
    if (ec600n_http_get(dev, backend_url, buf, max_len, 10000) != EC600N_OK) {
        return IRRIGATION_ERR_HTTP;
    }
    return irrigation_process_rest_payload(buf, NULL, 0);
}

irrigation_status_t irrigation_report_status_to_backend(ec600n_device_t *dev,
                                                        const char *backend_url,
                                                        const char *device_id)
{
    static char s_json_body[256];
    static char s_http_resp[128];
    if (dev == NULL || backend_url == NULL) return IRRIGATION_ERR_PARAM;

    snprintf(s_json_body, sizeof(s_json_body),
             "{\"device_id\":\"%s\",\"pump\":%d,\"valve1\":%d,\"valve2\":%d,\"valve3\":%d}",
             device_id ? device_id : s_system.device_id,
             s_system.pump ? 1 : 0,
             s_system.rows[0].valve ? 1 : 0,
             s_system.rows[1].valve ? 1 : 0,
             s_system.rows[2].valve ? 1 : 0);

    return (ec600n_http_post(dev, backend_url, "application/json", s_json_body,
                             s_http_resp, sizeof(s_http_resp), 10000) == EC600N_OK)
           ? IRRIGATION_OK : IRRIGATION_ERR_HTTP;
}
