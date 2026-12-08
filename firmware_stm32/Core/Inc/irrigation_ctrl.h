/**
  ******************************************************************************
  * @file    irrigation_ctrl.h
  * @brief   Irrigation Actuator Controller, Round-Robin AUTO Scheduler,
  *          12-Nozzle Flow Calibration, Flash Persistence, and Backend MQTT
  *          Integration for STM32F401CCU6 + Quectel EC600N 4G Cat 1 Modem.
  *
  *          Hardware Pin Mapping:
  *            - PB4: Motor Water Pump Relay (HIGH = ON)
  *            - PB5: Solenoid Valve 1 / Row A Relay (HIGH = OPEN)
  *            - PB8: Solenoid Valve 2 / Row B Relay (HIGH = OPEN)
  *            - PB9: Solenoid Valve 3 / Row C Relay (HIGH = OPEN)
  *            - PA0: ADC1_IN0 (Soil Moisture B-1)
  *            - PA1: ADC1_IN1 (Soil Moisture B-3)
  *            - PA2: ADC1_IN2 (Soil Moisture C-1)
  *            - PA3: ADC1_IN3 (Soil Moisture C-3)
  *            - PC13: LED Heartbeat
  *
  *          Safety Interlock & Round-Robin AUTO Rules:
  *            1. Water pump PB4 is ONLY permitted to run when tank_ok == true
  *               and at least 1 valve is open (in AUTO: strictly 1 valve open).
  *            2. In AUTO mode, at most 1 row valve is open at any instant;
  *               rows with pending demand are served round-robin A -> B -> C -> A.
  *            3. Non-blocking hydraulic sequencing on row switch:
  *               flush water -> stop pump -> wait -> close old valve -> wait
  *               -> open new valve -> wait -> start pump.
  *            4. Water volume is integrated per nozzle from 12 calibrated
  *               rates (potDripRateLph[3][4]) across both AUTO and MANUAL.
  ******************************************************************************
  */

#ifndef __IRRIGATION_CTRL_H__
#define __IRRIGATION_CTRL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "ec600n.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define IRRIGATION_ROW_COUNT            3
#define IRRIGATION_POTS_PER_ROW         4
#define IRRIGATION_SOIL_SENSOR_COUNT    4
#define IRRIGATION_MAX_SCHEDULE_SLOTS   24

/* Round-Robin AUTO Slice & Calibration Bounds */
#define AUTO_SLICE_DEFAULT_SEC          300U
#define AUTO_SLICE_MIN_SEC              60U
#define AUTO_SLICE_MAX_SEC              3600U
#define POT_DRIP_MIN_LPH                0.1f
#define POT_DRIP_MAX_LPH                20.0f
#define POT_DRIP_DEFAULT_LPH            2.0f

/* Non-blocking Hydraulic Transition Delays (ms) */
#define AUTO_PUMP_STOP_WAIT_MS          250U
#define AUTO_VALVE_CLOSE_WAIT_MS        150U
#define AUTO_VALVE_OPEN_WAIT_MS         250U
#define RELAY_SETTLE_BLANKING_MS        500U

/* Row Operating Mode (README_FIRMWARE_MQTT.md Section 4) */
typedef enum {
    ROW_MODE_IDLE = 0,          /* "idle" */
    ROW_MODE_MANUAL,            /* "manual" */
    ROW_MODE_AUTO,              /* "auto" */
    ROW_MODE_SOAKING,           /* "soaking" */
    ROW_MODE_FAULT_LOCKED       /* "fault_locked" */
} irrigation_row_mode_t;

/* Status and error codes */
typedef enum {
    IRRIGATION_OK                     =  0,
    IRRIGATION_WARN_INTERLOCK_TRIPPED =  1, /* Pump denied/stopped: 0 valves open or tank empty */
    IRRIGATION_ERR_PARAM              = -1,
    IRRIGATION_ERR_PARSE              = -2,
    IRRIGATION_ERR_HTTP               = -3
} irrigation_status_t;

/* State for each row (A=1, B=2, C=3) */
typedef struct {
    uint8_t               id;         /* 1 = Row A, 2 = Row B, 3 = Row C */
    bool                  valve;      /* Output state: true = OPEN, false = CLOSED */
    float                 daily_l;    /* Cumulative liters for this row today (UTC+7) */
    float                 flow_lpm;   /* Calibrated flow rate in L/min when active */
    irrigation_row_mode_t mode;       /* idle, manual, auto, soaking, fault_locked */
    bool                  pending;    /* Demand exists (running or waiting for slice) */
    float                 cycle_l;    /* Cumulative liters in current AUTO batch */
    uint32_t              active_sec; /* Cumulative active watering seconds in current batch */
} irrigation_row_state_t;

/* Global system state */
typedef struct {
    char                   device_id[32];   /* e.g. "stm32_hvnn_test_01" */
    uint32_t               seq;             /* Sequence counter incremented per telemetry packet */
    bool                   pump;            /* PB4 state: true = ON, false = OFF */
    bool                   tank_ok;         /* true = water sufficient, false = tank empty */
    char                   control_mode[10];/* "manual" or "auto" */
    int16_t                rssi_dbm;        /* Cellular signal in dBm */
    irrigation_row_state_t rows[IRRIGATION_ROW_COUNT];
} irrigation_system_state_t;

/* Configuration parameters from /config */
typedef struct {
    uint8_t  scheduleCount;                                              /* Number of active Row A schedule slots (1..24) */
    uint8_t  scheduleHour[IRRIGATION_MAX_SCHEDULE_SLOTS];                /* Schedule hours (0..23) */
    uint8_t  scheduleMinute[IRRIGATION_MAX_SCHEDULE_SLOTS];              /* Schedule minutes (0..59) */
    char     row1Mode[16];                                               /* "volume" or "duration" */
    uint16_t row1DurationSec;                                            /* Target active watering seconds for Row A */
    float    targetL[IRRIGATION_ROW_COUNT];                              /* [A, B, C] Target liters per batch */
    uint16_t maxSeconds[IRRIGATION_ROW_COUNT];                           /* [A, B, C] Safety max active seconds per batch */
    float    low[2];                                                     /* [B, C] Moisture lower threshold % */
    float    high[2];                                                    /* [B, C] Moisture upper threshold % */
    uint16_t soakSeconds[2];                                             /* [B, C] Soak interval seconds after batch */
    float    vpdHot;                                                     /* VPD hot threshold in kPa */
    float    vpdThresholdBoost;                                          /* Soil moisture threshold boost % */
    float    vpdVolumeBoost;                                             /* Volume boost multiplier */
    uint16_t soilDry[IRRIGATION_SOIL_SENSOR_COUNT];                      /* Calibration dry raw ADC [B-1, B-3, C-1, C-3] */
    uint16_t soilWet[IRRIGATION_SOIL_SENSOR_COUNT];                      /* Calibration wet raw ADC [B-1, B-3, C-1, C-3] */
    bool     floatLowLevel;                                              /* true: LOW level on float sensor = tank empty */
    uint16_t flowCalPulsesPerL[IRRIGATION_ROW_COUNT];                    /* Flow meter pulses per liter [A, B, C] */
    uint16_t noFlowDelaySec;                                             /* Delay before no-flow alarm in seconds */
    uint16_t autoSliceSeconds;                                           /* Max seconds per round-robin slice (60..3600, default 300) */
    float    potDripRateLph[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW]; /* Calibrated L/h for A-1..C-4 (0.1..20.0) */
    bool     dripCalibrated;                                             /* true if valid 12-nozzle calibration is active */
    uint32_t configVersion;                                              /* Monotonic configuration version */
} irrigation_config_t;

/* Per-row AUTO batch state (Section 5.1) */
typedef struct {
    bool     pending;              /* Demand exists (including while waiting for slice) */
    float    cycle_l;              /* Cumulative liters of entire batch across slices */
    uint64_t active_ms;            /* Cumulative ms when pump + row valve are active */
    uint32_t soak_remaining_ms;    /* Remaining soak interval ms for B/C */
    bool     snapshot_use_duration;/* Snapshot of row1Mode == "duration" at batch start */
    uint32_t snapshot_duration_ms; /* Snapshot of row1DurationSec * 1000 at batch start */
    float    snapshot_target_l;    /* Effective targetL captured at batch start */
    float    snapshot_soil_high;   /* Effective high moisture threshold captured at batch start */
    uint32_t snapshot_max_ms;      /* Safety maxSeconds * 1000 captured at batch start */
    uint32_t snapshot_soak_ms;     /* soakSeconds * 1000 captured at batch start */
    uint32_t job_id;               /* Batch identifier */
    char     last_reason[64];      /* Last termination / block reason */
} row_job_t;

/* Non-blocking hydraulic valve transition phases */
typedef enum {
    SCHED_PHASE_IDLE = 0,
    SCHED_PHASE_STOP_PUMP,
    SCHED_PHASE_CLOSE_OLD_VALVE,
    SCHED_PHASE_OPEN_NEW_VALVE,
    SCHED_PHASE_RUNNING
} auto_sched_phase_t;

/* Round-robin AUTO scheduler state (Section 5.1) */
typedef struct {
    int8_t             active_row;       /* -1: none; 0..2: A/B/C */
    int8_t             target_row;       /* -1: none; 0..2: next row during valve transition */
    uint8_t            next_row;         /* Starting row index for round-robin search (0..2) */
    uint32_t           slice_active_ms;  /* Active watering ms in current slice */
    uint32_t           slice_limit_ms;   /* Captured from autoSliceSeconds * 1000 at slice start */
    auto_sched_phase_t phase;            /* Hydraulic transition state machine phase */
    uint32_t           phase_elapsed_ms; /* Elapsed ms in current hydraulic transition phase */
} auto_scheduler_t;

/* Backward Compatibility Actuator State structure */
typedef struct {
    bool pump;      /* PB4: Motor water pump */
    bool valve1;    /* PB5: Valve 1 / Row A */
    bool valve2;    /* PB8: Valve 2 / Row B */
    bool valve3;    /* PB9: Valve 3 / Row C */
} irrigation_state_t;

/* Event Information structure for /events */
typedef struct {
    char    type[32];       /* Event type string */
    uint8_t row;            /* 1=A, 2=B, 3=C, 0=system */
    float   liters;         /* Liters or negative if none */
    bool    has_liters;     /* Whether liters is present */
    char    reason[96];     /* Reason string for detail.reason */
    bool    has_reason;     /* Whether detail.reason is present */
} irrigation_event_info_t;

/* -------------------------------------------------------------------------- */
/* Controller Lifecycle & Hardware Functions                                  */
/* -------------------------------------------------------------------------- */
typedef void (*irrigation_event_cb_t)(const irrigation_event_info_t *event);
void irrigation_set_event_callback(irrigation_event_cb_t cb);
void irrigation_init(void);
void irrigation_emergency_stop(void);
void irrigation_get_state(irrigation_state_t *state);
void irrigation_get_system_state(irrigation_system_state_t *state);
const irrigation_config_t* irrigation_get_config(void);
bool irrigation_is_pump_allowed(bool v1, bool v2, bool v3);
uint8_t irrigation_get_open_valves_count(bool v1, bool v2, bool v3);
uint32_t irrigation_get_last_relay_switch_tick(void);

/* -------------------------------------------------------------------------- */
/* Scheduler, Calibration & Flash Persistence Helpers                         */
/* -------------------------------------------------------------------------- */
void     irrigation_get_scheduler_state(auto_scheduler_t *sched_out, row_job_t jobs_out[IRRIGATION_ROW_COUNT]);
void     irrigation_get_pot_daily_liters(float pot_l_out[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW]);
void     irrigation_get_pot_cycle_liters(float pot_l_out[IRRIGATION_ROW_COUNT][IRRIGATION_POTS_PER_ROW]);
float    irrigation_get_row_calibrated_flow_lpm(uint8_t row);
bool     irrigation_is_row_calibrated(uint8_t row);
void     irrigation_set_calibrated(bool calibrated);
bool     irrigation_is_config_saved(void);
uint32_t irrigation_get_config_version(void);
bool     irrigation_load_config_from_flash(void);
bool     irrigation_save_config_to_flash(void);
void     irrigation_set_sensor_health(const bool soil_ok[IRRIGATION_SOIL_SENSOR_COUNT], bool env_ok);
void     irrigation_reset_daily_water(uint8_t row);

/* -------------------------------------------------------------------------- */
/* Hardware Control Helpers                                                   */
/* -------------------------------------------------------------------------- */
irrigation_status_t irrigation_set_state(bool pump, bool v1, bool v2, bool v3);
irrigation_status_t irrigation_apply_state(const irrigation_state_t *target, irrigation_state_t *actual);
bool                irrigation_set_row_valve(uint8_t row, bool open);
bool                irrigation_set_pump(bool on);
void                irrigation_set_control_mode(const char *mode);
void                irrigation_set_tank_ok(bool ok);
void                irrigation_clear_fault(void);

/* -------------------------------------------------------------------------- */
/* Science, Physics & Calibration Helpers                                     */
/* -------------------------------------------------------------------------- */
float irrigation_calc_vpd(float temp_c, float rh_pct);
float irrigation_calc_soil_pct(uint8_t sensor_idx, uint16_t adc_raw);
void  irrigation_step_physics(uint32_t delta_ms, const float soil_pct[4], float temp_c, float rh_pct);

/* -------------------------------------------------------------------------- */
/* Time & RTC Clock Synchronization                                           */
/* -------------------------------------------------------------------------- */
void irrigation_set_rtc_epoch(uint32_t epoch);
void irrigation_set_rtc_iso(const char *iso_str);
void irrigation_sync_time_from_ec600n(const ec600n_time_t *time);
void irrigation_get_iso_timestamp(char *buf, size_t max_len);
void irrigation_get_rtc_time_str(char *buf, size_t max_len);

/* -------------------------------------------------------------------------- */
/* MQTT / REST Payload Processors                                             */
/* -------------------------------------------------------------------------- */
/* Handles commands from /command */
bool irrigation_handle_command(const char *json_cmd, irrigation_event_info_t *event_out);

/* Handles configuration updates from /config */
bool irrigation_handle_config(const char *json_cfg);

/* Formats JSON telemetry packet for /data (README_FIRMWARE_MQTT.md Section 4) */
uint16_t irrigation_build_telemetry_json(char *buf,
                                        uint16_t max_len,
                                        const float soil_pct[4],
                                        float temp_c,
                                        float rh_pct,
                                        int16_t rssi_dbm);

/* Formats JSON event packet for /events (README_FIRMWARE_MQTT.md Section 8) */
uint16_t irrigation_build_event_json(char *buf,
                                     uint16_t max_len,
                                     const irrigation_event_info_t *event);

/* Legacy REST API string processor */
irrigation_status_t irrigation_process_rest_payload(const char *payload,
                                                    char *json_resp_out,
                                                    uint16_t max_resp_len);

/* Legacy REST API backend polling helpers */
irrigation_status_t irrigation_poll_backend_api(ec600n_device_t *dev,
                                                const char *backend_url,
                                                char *resp_buf,
                                                uint16_t resp_max_len);

irrigation_status_t irrigation_report_status_to_backend(ec600n_device_t *dev,
                                                        const char *backend_url,
                                                        const char *device_id);

#ifdef __cplusplus
}
#endif

#endif /* __IRRIGATION_CTRL_H__ */
