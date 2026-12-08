/**
  ******************************************************************************
  * @file    ec600n.h
  * @brief   Main API header for Quectel EC600N 4G LTE Module Firmware Driver.
  *          Implemented as specified in TESTED_EC600N_DEBUG.md.
  ******************************************************************************
  */

#ifndef __EC600N_H__
#define __EC600N_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ec600n_config.h"
#include "ec600n_uart.h"
#include "ec600n_parser.h"
#include "ec600n_mqtt.h"
#include <stdbool.h>
#include <stdint.h>

/* Firmware State Machine States (Section 11 & 15) */
typedef enum {
    EC600N_STATE_UNINITIALIZED = 0,
    EC600N_STATE_BOOT_WAIT,
    EC600N_STATE_AT_CHECK,
    EC600N_STATE_ECHO_OFF,
    EC600N_STATE_CMEE_CONFIG,
    EC600N_STATE_GET_INFO,
    EC600N_STATE_CHECK_SIM,
    EC600N_STATE_CHECK_SIGNAL,
    EC600N_STATE_WAIT_NETWORK,
    EC600N_STATE_CHECK_ATTACH,
    EC600N_STATE_CONFIG_APN,
    EC600N_STATE_ACTIVATE_PDP,
    EC600N_STATE_CHECK_IP,
    EC600N_STATE_CONFIG_TLS,
    EC600N_STATE_CONFIG_MQTT,
    EC600N_STATE_MQTT_OPEN,
    EC600N_STATE_MQTT_CONNECT,
    EC600N_STATE_MQTT_SUBSCRIBE,
    EC600N_STATE_MQTT_PUBLISH_TEST,
    EC600N_STATE_READY,
    EC600N_STATE_DISCONNECTED,
    EC600N_STATE_RECONNECT_WAIT,
    EC600N_STATE_ERROR
} ec600n_state_t;

/* SIM Status */
typedef enum {
    EC600N_SIM_UNKNOWN = 0,
    EC600N_SIM_READY,
    EC600N_SIM_PIN_REQUIRED,
    EC600N_SIM_PUK_REQUIRED,
    EC600N_SIM_NOT_INSERTED,
    EC600N_SIM_ERROR
} ec600n_sim_status_t;

/* Network Registration Status */
typedef enum {
    EC600N_NET_NOT_REGISTERED = 0,
    EC600N_NET_REGISTERED_HOME,
    EC600N_NET_SEARCHING,
    EC600N_NET_DENIED,
    EC600N_NET_UNKNOWN_STAT,
    EC600N_NET_REGISTERED_ROAMING
} ec600n_net_stat_t;

/* Signal Quality Info */
typedef struct {
    uint8_t rssi;          /* 0..31, 99 = unknown */
    uint8_t ber;           /* 0..7, 99 = unknown */
    int16_t rssi_dbm;      /* Calculated in dBm (-113 to -51 dBm) */
    uint8_t bars;          /* 0 to 5 signal strength bars */
} ec600n_signal_t;

/* Device Hardware & Firmware Information */
typedef struct {
    char model[32];
    char fw_rev[32];
    char imei[24];
    char imsi[24];
    char iccid[24];
} ec600n_info_t;

/* Network Information */
typedef struct {
    ec600n_net_stat_t status;
    char              operator_name[32];
    char              ip_address[20];
    ec600n_signal_t   signal;
} ec600n_net_info_t;

/* Real-Time Clock / Date-Time */
typedef struct {
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    int8_t   tz_quarters;
} ec600n_time_t;

/* Subscribed Topic Entry */
typedef struct {
    char    topic[64];
    uint8_t qos;
    bool    active;
} ec600n_sub_entry_t;

/* Main Driver Structure */
typedef struct {
    UART_HandleTypeDef  *huart;
    ec600n_state_t       state;
    ec600n_info_t        info;
    ec600n_sim_status_t  sim_status;
    ec600n_net_info_t    net_info;

    /* Reconnect management */
    uint8_t              reconnect_step;
    uint32_t             reconnect_timer;

    /* Subscriptions cache for auto-resubscription upon reconnect */
    ec600n_sub_entry_t   sub_topics[EC600N_MAX_SUB_TOPICS];
    uint8_t              sub_count;

    /* Callbacks */
    ec600n_mqtt_recv_cb_t mqtt_recv_cb;
} ec600n_device_t;

extern ec600n_device_t g_ec600n_dev;

/* -------------------------------------------------------------------------- */
/* Standard APIs specified in Section 12 of TESTED_EC600N_DEBUG.md            */
/* -------------------------------------------------------------------------- */
void EC600N_Init(void);
void EC600N_Process(void);
bool EC600N_IsReady(void);
bool EC600N_IsMQTTConnected(void);
bool EC600N_Publish(const char *topic, const uint8_t *payload, uint16_t length);
bool EC600N_PublishEx(const char *topic, const uint8_t *payload, uint16_t length, uint8_t qos, uint8_t retain);
bool EC600N_Subscribe(const char *topic, uint8_t qos);
void EC600N_Reconnect(void);
bool EC600N_SoftReset(void);
bool EC600N_NeedsResetAlert(void);
void EC600N_ClearResetAlert(void);

/* Additional Helper & Status APIs */
void                EC600N_SetMQTTRecvCallback(ec600n_mqtt_recv_cb_t cb);
ec600n_state_t      EC600N_GetState(void);
const char*         EC600N_GetStateName(ec600n_state_t state);
const char*         EC600N_GetIP(void);
int16_t             EC600N_GetRssiDbm(void);
uint8_t             EC600N_GetSignalBars(void);
const ec600n_info_t* EC600N_GetDeviceInfo(void);

/* -------------------------------------------------------------------------- */
/* Compatibility Interfaces for Existing Applications                         */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_init(ec600n_device_t *dev, UART_HandleTypeDef *huart);
void         ec600n_process(ec600n_device_t *dev);
ec600n_err_t ec600n_check_communication(ec600n_device_t *dev);
ec600n_err_t ec600n_echo(ec600n_device_t *dev, bool enable);
ec600n_err_t ec600n_get_device_info(ec600n_device_t *dev);
ec600n_err_t ec600n_check_sim(ec600n_device_t *dev);
ec600n_err_t ec600n_get_signal(ec600n_device_t *dev, ec600n_signal_t *signal);
ec600n_err_t ec600n_wait_network_registered(ec600n_device_t *dev, uint32_t timeout_ms);
ec600n_err_t ec600n_activate_pdp(ec600n_device_t *dev, const char *apn, const char *user, const char *pwd);
ec600n_err_t ec600n_get_ip(ec600n_device_t *dev, char *ip_buf, uint8_t max_len);
ec600n_err_t ec600n_get_time(ec600n_device_t *dev, ec600n_time_t *time);
ec600n_err_t ec600n_sync_ntp(ec600n_device_t *dev, const char *server);
ec600n_err_t ec600n_ping(ec600n_device_t *dev, const char *host, uint32_t *rtt_ms);

typedef struct {
    const char *broker;
    uint16_t    port;
    const char *client_id;
    const char *username;
    const char *password;
    uint8_t     keepalive_sec;
    uint8_t     clean_session;
} ec600n_mqtt_cfg_t;

typedef struct {
    uint8_t index;
    char    sender[24];
    char    timestamp[24];
    char    text[160];
} ec600n_sms_t;

typedef void (*ec600n_sms_recv_cb_t)(uint8_t index);

ec600n_err_t ec600n_mqtt_connect(ec600n_device_t *dev, const ec600n_mqtt_cfg_t *cfg);
ec600n_err_t ec600n_mqtt_publish(ec600n_device_t *dev, const char *topic, const char *payload, uint8_t qos, uint8_t retain);
ec600n_err_t ec600n_mqtt_subscribe(ec600n_device_t *dev, const char *topic, uint8_t qos);
void         ec600n_set_mqtt_recv_cb(ec600n_device_t *dev, ec600n_mqtt_recv_cb_t cb);
void         ec600n_set_sms_recv_cb(ec600n_device_t *dev, ec600n_sms_recv_cb_t cb);
ec600n_err_t ec600n_sms_read(ec600n_device_t *dev, uint8_t index, ec600n_sms_t *sms);
ec600n_err_t ec600n_sms_delete(ec600n_device_t *dev, uint8_t index);
ec600n_err_t ec600n_http_get(ec600n_device_t *dev, const char *url, char *response, uint16_t max_len, uint32_t timeout_ms);
ec600n_err_t ec600n_http_post(ec600n_device_t *dev, const char *url, const char *content_type, const char *body, char *response, uint16_t max_len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __EC600N_H__ */
