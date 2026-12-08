/**
  ******************************************************************************
  * @file    ec600n_mqtt.h
  * @brief   Quectel EC600N Hardware MQTT client with TLS 1.2 and URC sync.
  ******************************************************************************
  */

#ifndef __EC600N_MQTT_H__
#define __EC600N_MQTT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ec600n_parser.h"
#include <stdbool.h>
#include <stdint.h>

/* Callback Signatures */
typedef void (*ec600n_mqtt_recv_cb_t)(const char *topic, const uint8_t *payload, uint16_t len);
typedef void (*ec600n_mqtt_status_cb_t)(bool connected);

/* MQTT State Structure */
typedef struct {
    bool     is_configured;
    bool     is_opened;
    bool     is_connected;
    uint16_t next_pub_msgid;
    uint16_t next_sub_msgid;

    /* URC Async Synchronization */
    volatile bool open_pending;
    volatile int  open_result;
    volatile bool conn_pending;
    volatile int  conn_result;
    volatile int  conn_ret_code;
    volatile bool pub_pending;
    volatile int  pub_result;
    volatile uint16_t pub_msgid_expected;
    volatile bool sub_pending;
    volatile int  sub_result;
    volatile uint16_t sub_msgid_expected;

    /* User Callbacks */
    ec600n_mqtt_recv_cb_t   recv_cb;
    ec600n_mqtt_status_cb_t status_cb;
} ec600n_mqtt_ctx_t;

extern ec600n_mqtt_ctx_t g_ec600n_mqtt;

/* MQTT Lifecycle & Config */
ec600n_err_t ec600n_mqtt_init(void);
ec600n_err_t ec600n_mqtt_cfg_tls(uint8_t ssl_ctx, uint8_t version, uint8_t sni, uint8_t seclevel);
ec600n_err_t ec600n_mqtt_cfg_params(uint8_t client_idx, uint8_t ssl_ctx, uint8_t version, uint8_t pdpcid, uint16_t keepalive);
ec600n_err_t ec600n_mqtt_cfg_will(uint8_t client_idx, const char *topic, const char *msg, uint8_t qos, uint8_t retain);

/* MQTT Connection Management */
ec600n_err_t ec600n_mqtt_client_open(uint8_t client_idx, const char *host, uint16_t port, uint32_t timeout_ms);
ec600n_err_t ec600n_mqtt_client_conn(uint8_t client_idx, const char *client_id, const char *user, const char *pwd, uint32_t timeout_ms);
ec600n_err_t ec600n_mqtt_client_disc(uint8_t client_idx);
bool         ec600n_mqtt_is_connected(void);

/* MQTT Publish & Subscribe */
ec600n_err_t ec600n_mqtt_client_pub(uint8_t client_idx,
                                    const char *topic,
                                    const uint8_t *payload,
                                    uint16_t length,
                                    uint8_t qos,
                                    uint8_t retain,
                                    uint32_t timeout_ms);

ec600n_err_t ec600n_mqtt_client_sub(uint8_t client_idx,
                                    const char *topic,
                                    uint8_t qos,
                                    uint32_t timeout_ms);

/* Callback Registration */
void ec600n_mqtt_set_recv_cb(ec600n_mqtt_recv_cb_t cb);
void ec600n_mqtt_set_status_cb(ec600n_mqtt_status_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* __EC600N_MQTT_H__ */
