/**
  ******************************************************************************
  * @file    console_cli.c
  * @brief   Implementation of Interactive CLI over USB CDC Virtual COM.
  ******************************************************************************
  */

#include "console_cli.h"
#include "ec600n.h"
#include "aht30.h"
#include "i2c.h"
#include "rtc.h"
#include "irrigation_ctrl.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

#define CLI_BUFFER_SIZE         64

volatile system_mode_t g_current_mode = SYS_MODE_DEBUG;

static char            s_rx_line[CLI_BUFFER_SIZE];
static uint8_t         s_rx_idx = 0;
static volatile bool   s_cmd_pending = false;
static char            s_pending_cmd[CLI_BUFFER_SIZE];

/* Forward declaration */
static void execute_command(const char *cmd_line);
static void print_help(void);
static void print_status(void);

const char* console_get_mode_name(system_mode_t mode)
{
    switch (mode) {
        case SYS_MODE_DEBUG:  return "SENSOR_DEBUG (USB Test)";
        case SYS_MODE_NORMAL: return "NORMAL (EC600N 4G MQTT)";
        default:              return "UNKNOWN";
    }
}

void console_cli_init(system_mode_t default_mode)
{
    g_current_mode = default_mode;
    s_rx_idx = 0;
    s_cmd_pending = false;
    memset(s_rx_line, 0, sizeof(s_rx_line));
    memset(s_pending_cmd, 0, sizeof(s_pending_cmd));
}

void console_process_rx(const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        char c = (char)data[i];
        if (c == '\r' || c == '\n') {
            if (s_rx_idx > 0) {
                s_rx_line[s_rx_idx] = '\0';
                if (!s_cmd_pending) {
                    strncpy(s_pending_cmd, s_rx_line, sizeof(s_pending_cmd) - 1);
                    s_pending_cmd[sizeof(s_pending_cmd) - 1] = '\0';
                    s_cmd_pending = true;
                }
                s_rx_idx = 0;
            }
        } else if (c == '\b' || c == 0x7F) {
            if (s_rx_idx > 0) {
                s_rx_idx--;
            }
        } else if (s_rx_idx < sizeof(s_rx_line) - 1) {
            if (c >= ' ' && c <= '~') {
                s_rx_line[s_rx_idx++] = c;
            }
        }
    }
}

void console_cli_process(void)
{
    if (!s_cmd_pending) return;

    char cmd[CLI_BUFFER_SIZE];
    __disable_irq();
    strncpy(cmd, s_pending_cmd, sizeof(cmd) - 1);
    cmd[sizeof(cmd) - 1] = '\0';
    s_cmd_pending = false;
    __enable_irq();

    execute_command(cmd);
}

static void trim_and_lower(char *str)
{
    if (str == NULL) return;

    /* Trim leading spaces */
    char *p = str;
    while (*p && isspace((unsigned char)*p)) p++;
    if (p != str) {
        memmove(str, p, strlen(p) + 1);
    }

    /* Trim trailing spaces */
    int len = (int)strlen(str);
    while (len > 0 && isspace((unsigned char)str[len - 1])) {
        str[--len] = '\0';
    }

    /* Convert to lowercase */
    for (int i = 0; str[i]; i++) {
        str[i] = (char)tolower((unsigned char)str[i]);
    }
}

void system_jump_to_dfu(void)
{
    ec600n_log("\r\n====================================================================\r\n");
    ec600n_log("   >>> REBOOTING INTO STM32 USB DFU BOOTLOADER MODE... <<<          \r\n");
    ec600n_log("   Device will restart as 'STM32 BOOTLOADER' for firmware flash.   \r\n");
    ec600n_log("====================================================================\r\n\r\n");

    HAL_Delay(250);

    /* 1. Enable write access to Backup Domain */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_DBP;

    /* 2. Write Magic Word into RTC Backup Register and top of SRAM */
    RTC->BKP0R = DFU_BOOT_MAGIC_WORD;
    DFU_RAM_FLAG = DFU_BOOT_MAGIC_WORD;

    /* 3. Disconnect USB pullup/lines and trigger software reset */
    HAL_Delay(50);
    NVIC_SystemReset();
}

static void print_help(void)
{
    ec600n_log("\r\n======================== CONSOLE COMMANDS ========================\r\n");
    ec600n_log("  debug   / test   : Chuyen sang CHE DO DEBUG TEST (tat 4G, log sensor)\r\n");
    ec600n_log("  normal  / run    : Chuyen sang CHE DO CHAY THAT (bat 4G EC600N, MQTT)\r\n");
    ec600n_log("  dfu     / boot   : Reboot sang CHE DO DFU BOOTLOADER de nap firmware\r\n");
    ec600n_log("  status           : Xem trang thai he thong, mode va cam bien\r\n");
    ec600n_log("  time [val]       : Xem hoac set RTC ('time', 'time 1794531600' hoac 'time 2026-11-13 08:00:00')\r\n");
    ec600n_log("  reboot  / reset  : Khoi dong lai vi dieu khien (System Reset)\r\n");
    ec600n_log("  help    / ?      : Hien thi huong dan nay\r\n");
    ec600n_log("==================================================================\r\n\r\n");
}

static void print_status(void)
{
    ec600n_log("\r\n---------------------- SYSTEM STATUS ----------------------\r\n");
    ec600n_log(" Current Mode : %s\r\n", console_get_mode_name(g_current_mode));
    ec600n_log(" System Uptime: %lu ms\r\n", HAL_GetTick());

    /* RTC status */
    char rtc_buf[40];
    rtc_get_iso_str(rtc_buf, sizeof(rtc_buf));
    ec600n_log(" Hardware RTC : %s | Epoch: %lu | Synced: %s\r\n",
               rtc_buf, (unsigned long)rtc_get_epoch(),
               rtc_is_synced() ? "YES (Cloud Synced)" : "NO (Default/Running)");

    /* AHT30 status */
    float temp_c = 0.0f, rh_pct = 0.0f;
    bool aht_ok = aht30_read(&hi2c1, &temp_c, &rh_pct);
    if (aht_ok) {
        float vpd = irrigation_calc_vpd(temp_c, rh_pct);
        ec600n_log(" AHT30 Sensor : OK | Temp: %.1f C | RH: %.1f %% | VPD: %.2f kPa\r\n", temp_c, rh_pct, vpd);
    } else {
        ec600n_log(" AHT30 Sensor : NOT DETECTED or ERROR\r\n");
    }

    /* EC600N 4G status */
    if (g_current_mode == SYS_MODE_NORMAL) {
        ec600n_log(" EC600N State : %s\r\n", EC600N_GetStateName(g_ec600n_dev.state));
        ec600n_log(" MQTT Status  : %s\r\n", EC600N_IsMQTTConnected() ? "CONNECTED" : "DISCONNECTED");
        ec600n_log(" 4G RSSI      : %d dBm\r\n", EC600N_GetRssiDbm());
    } else {
        ec600n_log(" EC600N Modem : PAUSED (Debug Mode active)\r\n");
    }

    /* Actuator & Scheduler status */
    irrigation_system_state_t st;
    irrigation_get_system_state(&st);
    const irrigation_config_t *cfg = irrigation_get_config();
    auto_scheduler_t sched;
    row_job_t jobs[IRRIGATION_ROW_COUNT];
    irrigation_get_scheduler_state(&sched, jobs);

    ec600n_log(" Control Mode : %s | Motor Pump: %s (Tank: %s)\r\n",
               st.control_mode, st.pump ? "ON" : "OFF", st.tank_ok ? "OK" : "EMPTY");
    ec600n_log(" Valves (1..3): V1=%s (%.4f L, pend=%d) | V2=%s (%.4f L, pend=%d) | V3=%s (%.4f L, pend=%d)\r\n",
               st.rows[0].valve ? "OPEN" : "CLOSED", st.rows[0].daily_l, jobs[0].pending ? 1 : 0,
               st.rows[1].valve ? "OPEN" : "CLOSED", st.rows[1].daily_l, jobs[1].pending ? 1 : 0,
               st.rows[2].valve ? "OPEN" : "CLOSED", st.rows[2].daily_l, jobs[2].pending ? 1 : 0);
    if (cfg != NULL) {
        ec600n_log(" AUTO Slice   : %u s (active_row=%d, slice_ms=%lu/%lu) | CfgVer=%lu (Flash=%s)\r\n",
                   (unsigned int)cfg->autoSliceSeconds,
                   (int)sched.active_row,
                   (unsigned long)sched.slice_active_ms,
                   (unsigned long)sched.slice_limit_ms,
                   (unsigned long)cfg->configVersion,
                   irrigation_is_config_saved() ? "SAVED" : "UNSAVED");
        ec600n_log(" Drip A1..A4  : %.2f, %.2f, %.2f, %.2f L/h | B1..B4: %.2f, %.2f, %.2f, %.2f L/h | C1..C4: %.2f, %.2f, %.2f, %.2f L/h\r\n",
                   cfg->potDripRateLph[0][0], cfg->potDripRateLph[0][1], cfg->potDripRateLph[0][2], cfg->potDripRateLph[0][3],
                   cfg->potDripRateLph[1][0], cfg->potDripRateLph[1][1], cfg->potDripRateLph[1][2], cfg->potDripRateLph[1][3],
                   cfg->potDripRateLph[2][0], cfg->potDripRateLph[2][1], cfg->potDripRateLph[2][2], cfg->potDripRateLph[2][3]);
    }
    ec600n_log("-----------------------------------------------------------\r\n\r\n");
}

static void execute_command(const char *cmd_line)
{
    char cmd[CLI_BUFFER_SIZE];
    strncpy(cmd, cmd_line, sizeof(cmd) - 1);
    cmd[sizeof(cmd) - 1] = '\0';
    trim_and_lower(cmd);

    if (strlen(cmd) == 0) return;

    ec600n_log("\r\n[CLI] Command received: '%s'\r\n", cmd);

    if (strcmp(cmd, "debug") == 0 || strcmp(cmd, "test") == 0) {
        if (g_current_mode != SYS_MODE_DEBUG) {
            g_current_mode = SYS_MODE_DEBUG;
            ec600n_log(">>> SWITCHED TO SENSOR DEBUG TEST MODE <<<\r\n");
            ec600n_log(" - EC600N 4G LTE communication PAUSED\r\n");
            ec600n_log(" - Soil moisture (PA0..PA3) & AHT30 log active (1s interval)\r\n");
        } else {
            ec600n_log("[CLI] Already in SENSOR DEBUG mode.\r\n");
        }
    }
    else if (strcmp(cmd, "normal") == 0 || strcmp(cmd, "run") == 0) {
        if (g_current_mode != SYS_MODE_NORMAL) {
            g_current_mode = SYS_MODE_NORMAL;
            ec600n_log(">>> SWITCHED TO NORMAL PRODUCTION MODE <<<\r\n");
            ec600n_log(" - EC600N 4G LTE Modem ACTIVATED\r\n");
            ec600n_log(" - MQTT Broker connection & Periodic Telemetry resumed\r\n");
        } else {
            ec600n_log("[CLI] Already in NORMAL mode.\r\n");
        }
    }
    else if (strcmp(cmd, "dfu") == 0 || strcmp(cmd, "boot") == 0) {
        system_jump_to_dfu();
    }
    else if (strcmp(cmd, "status") == 0) {
        print_status();
    }
    else if (strncmp(cmd, "time", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg && isspace((unsigned char)*arg)) arg++;
        if (*arg == '\0') {
            char iso[40];
            rtc_get_iso_str(iso, sizeof(iso));
            ec600n_log("[RTC] Current Time: %s | Epoch: %lu | Synced: %s\r\n",
                       iso, (unsigned long)rtc_get_epoch(),
                       rtc_is_synced() ? "YES (Cloud Synced)" : "NO (Default/Running)");
        } else {
            if (isdigit((unsigned char)*arg)) {
                if (strchr(arg, '-') != NULL || strchr(arg, '/') != NULL) {
                    if (rtc_set_iso(arg)) {
                        char iso[40];
                        rtc_get_iso_str(iso, sizeof(iso));
                        ec600n_log("[RTC] Successfully set RTC to ISO: %s\r\n", iso);
                    } else {
                        ec600n_log("[RTC] Error parsing ISO time format. Expected: YYYY-MM-DD HH:MM:SS\r\n");
                    }
                } else {
                    uint32_t ep = (uint32_t)strtoul(arg, NULL, 10);
                    if (ep >= 1000000000 && rtc_set_epoch(ep, 7)) {
                        char iso[40];
                        rtc_get_iso_str(iso, sizeof(iso));
                        ec600n_log("[RTC] Successfully set RTC from Epoch %lu -> %s\r\n", (unsigned long)ep, iso);
                    } else {
                        ec600n_log("[RTC] Invalid epoch value: '%s'\r\n", arg);
                    }
                }
            } else {
                ec600n_log("[RTC] Usage: 'time' OR 'time YYYY-MM-DD HH:MM:SS' OR 'time <epoch>'\r\n");
            }
        }
    }
    else if (strcmp(cmd, "reboot") == 0 || strcmp(cmd, "reset") == 0) {
        ec600n_log("[CLI] Rebooting MCU...\r\n");
        HAL_Delay(100);
        NVIC_SystemReset();
    }
    else if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help();
    }
    else {
        ec600n_log("[CLI] Unknown command: '%s'. Type 'help' for command list.\r\n", cmd);
    }
}
