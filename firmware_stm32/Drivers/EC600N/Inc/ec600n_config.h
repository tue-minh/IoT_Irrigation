/**
  ******************************************************************************
  * @file    ec600n_config.h
  * @brief   System configuration constants for Quectel EC600N 4G LTE driver
  *          according to TESTED_EC600N_DEBUG.md.
  ******************************************************************************
  */

#ifndef __EC600N_CONFIG_H__
#define __EC600N_CONFIG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* -------------------------------------------------------------------------- */
/* Debug Logging Configuration                                                */
/* -------------------------------------------------------------------------- */
#define EC600N_DEBUG_ENABLE             1       /* 1 = Enable debug logging, 0 = Disable */
#define EC600N_DEBUG_USE_USB_CDC        1       /* 1 = Output via USB CDC (Virtual COM), 0 = printf */
#define EC600N_DEBUG_DUMP_AT            1       /* 1 = Dump all raw AT commands and responses */

/* -------------------------------------------------------------------------- */
/* Cellular / SIM / APN Configuration (MobiFone tested)                       */
/* -------------------------------------------------------------------------- */
#define EC600N_SIM_OPERATOR             "MobiFone"
#define EC600N_APN                      "m-wap"
#define EC600N_APN_USER                 ""
#define EC600N_APN_PWD                  ""
#define EC600N_APN_AUTH                 0       /* 0 = None, 1 = PAP, 2 = CHAP (0 tested for MobiFone) */
#define EC600N_PDP_CONTEXT_ID           1       /* PDP context index 1 */

/* -------------------------------------------------------------------------- */
/* TLS 1.2 Configuration (Section 5)                                          */
/* -------------------------------------------------------------------------- */
#define EC600N_SSL_CTX_ID               1       /* SSL Context ID 1 */
#define EC600N_SSL_VERSION              4       /* 4 = TLS 1.2 */
#define EC600N_SSL_SNI                  1       /* 1 = Enable Server Name Indication (SNI) */
#define EC600N_SSL_SECLEVEL             0       /* 0 = No verification (for testing) */

/* -------------------------------------------------------------------------- */
/* MQTT Broker & Client Configuration (README_FIRMWARE_MQTT.md & TESTED)       */
/* -------------------------------------------------------------------------- */
#define EC600N_MQTT_CLIENT_IDX          1       /* Client index 1 */
#define EC600N_MQTT_BROKER_HOST         "m12dfadd.ala.asia-southeast1.emqxsl.com"
#define EC600N_MQTT_BROKER_PORT         8883    /* Secure MQTTS port */
#define EC600N_DEVICE_ID                "stm32_hvnn_test_01"
#define EC600N_MQTT_CLIENT_ID           "ec600n_" EC600N_DEVICE_ID
#define EC600N_MQTT_USERNAME            "STM32F4"
// #define EC600N_MQTT_USERNAME            "tomato"
#define EC600N_MQTT_PASSWORD            "1"
// #define EC600N_MQTT_PASSWORD            "tomato"
#define EC600N_MQTT_KEEPALIVE_SEC       60      /* Keepalive interval 60s */
#define EC600N_MQTT_VERSION             4       /* 4 = MQTT 3.1.1 */
#define EC600N_MQTT_SSL_ENABLE          1       /* 1 = Enable SSL for MQTT client */

/* Standard Backend Topics (matching backend/mqtt.py) */
#define EC600N_TOPIC_DATA               "iot/devices/" EC600N_DEVICE_ID "/data"
#define EC600N_TOPIC_COMMAND            "iot/devices/" EC600N_DEVICE_ID "/command"
#define EC600N_TOPIC_CONFIG             "iot/devices/" EC600N_DEVICE_ID "/config"
#define EC600N_TOPIC_STATUS             "iot/devices/" EC600N_DEVICE_ID "/status"
#define EC600N_TOPIC_EVENTS             "iot/devices/" EC600N_DEVICE_ID "/events"

/* Default fallback topics */
#define EC600N_MQTT_PUB_TOPIC_DEFAULT   EC600N_TOPIC_DATA
#define EC600N_MQTT_SUB_TOPIC_DEFAULT   EC600N_TOPIC_COMMAND
#define EC600N_MQTT_TEST_PAYLOAD        "online"

/* Legacy Irrigation Topics (deprecated) */
#define EC600N_TOPIC_IRRIGATION_CONTROL "irrigation/node_01/control"
#define EC600N_TOPIC_IRRIGATION_ACK     "irrigation/node_01/ack"
#define EC600N_TOPIC_IRRIGATION_SENSORS "irrigation/node_01/sensors"
#define EC600N_TOPIC_IRRIGATION_SYNC    "irrigation/node_01/sync_req"

/* -------------------------------------------------------------------------- */
/* Buffer Sizes & Internal Limits (Section 13)                                */
/* -------------------------------------------------------------------------- */
#define EC600N_DMA_RX_BUFFER_SIZE       2048    /* Hardware DMA RX buffer size */
#define EC600N_DMA_TX_BUFFER_SIZE       2048    /* Hardware DMA TX buffer size (enables large JSON payloads) */
#define EC600N_RING_BUFFER_SIZE         4096    /* Software circular FIFO ring buffer */
#define EC600N_LINE_BUFFER_SIZE         2048    /* Maximum length for a single AT response line */
#define EC600N_CMD_RESP_BUFFER_SIZE     2048    /* Maximum buffer size for command responses */
#define EC600N_MAX_URC_HANDLERS         16      /* Maximum registered URC handlers */
#define EC600N_MAX_SUB_TOPICS           8       /* Maximum concurrent subscribed topics */

/* -------------------------------------------------------------------------- */
/* Timeouts (ms)                                                              */
/* -------------------------------------------------------------------------- */
#define EC600N_DEFAULT_TIMEOUT_MS       2000
#define EC600N_CMD_TIMEOUT_MS           3000
#define EC600N_BOOT_WAIT_MS             3000    /* Delay for module startup stabilization */
#define EC600N_NET_REG_TIMEOUT_MS       30000   /* Timeout waiting for LTE attach/registration */
#define EC600N_PDP_ACT_TIMEOUT_MS       30000   /* Timeout for PDP context activation (QIACT) */
#define EC600N_MQTT_OPEN_TIMEOUT_MS     30000   /* Timeout waiting for +QMTOPEN: 1,0 */
#define EC600N_MQTT_CONN_TIMEOUT_MS     20000   /* Timeout waiting for +QMTCONN: 1,0,0 */
#define EC600N_MQTT_PUB_TIMEOUT_MS      5000    /* Timeout waiting for prompt and +QMTPUBEX: 1,0,0 */
#define EC600N_MQTT_SUB_TIMEOUT_MS      5000    /* Timeout waiting for +QMTSUB: 1,1,0,0 */

/* -------------------------------------------------------------------------- */
/* Reconnect Backoff Delays (2s, 5s, 10s, 30s -> repeat 30s infinitely)       */
/* -------------------------------------------------------------------------- */
#define EC600N_RECONNECT_STEPS          4
static const uint32_t c_ec600n_reconnect_delays[EC600N_RECONNECT_STEPS] = {
    2000, 5000, 10000, 30000
};

#ifdef __cplusplus
}
#endif

#endif /* __EC600N_CONFIG_H__ */
