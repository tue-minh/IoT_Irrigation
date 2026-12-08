/**
  ******************************************************************************
  * @file    ec600n_mqtt.c
  * @brief   Implementation of Quectel EC600N Hardware MQTT client with TLS 1.2
  *          and asynchronous URC synchronization.
  ******************************************************************************
  */

#include "ec600n_mqtt.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

ec600n_mqtt_ctx_t g_ec600n_mqtt;

/* -------------------------------------------------------------------------- */
/* URC Callbacks                                                              */
/* -------------------------------------------------------------------------- */
static void on_urc_qmtopen(const char *line, void *user_data)
{
    (void)user_data;
    /* Format: +QMTOPEN: <client_idx>,<result> */
    int client_idx = -1;
    int result = -1;
    if (sscanf(line, "+QMTOPEN: %d,%d", &client_idx, &result) >= 2) {
        g_ec600n_mqtt.open_result = result;
        g_ec600n_mqtt.open_pending = false;
        if (result == 0) {
            g_ec600n_mqtt.is_opened = true;
            ec600n_log("[EC600N MQTT] Broker connection opened successfully\r\n");
        } else {
            g_ec600n_mqtt.is_opened = false;
            ec600n_log("[EC600N MQTT] Broker open failed with code: %d\r\n", result);
        }
    }
}

static void on_urc_qmtconn(const char *line, void *user_data)
{
    (void)user_data;
    /* Format: +QMTCONN: <client_idx>,<result>[,<ret_code>] */
    int client_idx = -1;
    int result = -1;
    int ret_code = 0;
    int parsed = sscanf(line, "+QMTCONN: %d,%d,%d", &client_idx, &result, &ret_code);
    if (parsed >= 2) {
        g_ec600n_mqtt.conn_result = result;
        g_ec600n_mqtt.conn_ret_code = (parsed >= 3) ? ret_code : 0;
        g_ec600n_mqtt.conn_pending = false;

        if (result == 0 && g_ec600n_mqtt.conn_ret_code == 0) {
            g_ec600n_mqtt.is_connected = true;
            ec600n_log("[EC600N MQTT] Client connected & logged in successfully\r\n");
            if (g_ec600n_mqtt.status_cb) {
                g_ec600n_mqtt.status_cb(true);
            }
        } else {
            g_ec600n_mqtt.is_connected = false;
            ec600n_log("[EC600N MQTT] Client connect failed (result:%d, code:%d)\r\n",
                       result, g_ec600n_mqtt.conn_ret_code);
        }
    }
}

static void on_urc_qmtpubex(const char *line, void *user_data)
{
    (void)user_data;
    /* Format: +QMTPUBEX: <client_idx>,<msgid>,<result> */
    int client_idx = -1;
    uint16_t msgid = 0;
    int result = -1;
    if (sscanf(line, "+QMTPUBEX: %d,%hu,%d", &client_idx, &msgid, &result) >= 3) {
        g_ec600n_mqtt.pub_result = result;
        g_ec600n_mqtt.pub_pending = false;
        if (result == 0) {
            ec600n_log("[EC600N MQTT] Publish ACK received (msgid:%u)\r\n", msgid);
        } else {
            ec600n_log("[EC600N MQTT] Publish failed (msgid:%u, result:%d)\r\n", msgid, result);
        }
    }
}

static void on_urc_qmtsub(const char *line, void *user_data)
{
    (void)user_data;
    /* Format: +QMTSUB: <client_idx>,<msgid>,<result>[,<granted_qos>] */
    int client_idx = -1;
    uint16_t msgid = 0;
    int result = -1;
    if (sscanf(line, "+QMTSUB: %d,%hu,%d", &client_idx, &msgid, &result) >= 3) {
        g_ec600n_mqtt.sub_result = result;
        g_ec600n_mqtt.sub_pending = false;
        if (result == 0) {
            ec600n_log("[EC600N MQTT] Subscribe ACK received (msgid:%u)\r\n", msgid);
        } else {
            ec600n_log("[EC600N MQTT] Subscribe failed (msgid:%u, result:%d)\r\n", msgid, result);
        }
    }
}

static void on_urc_qmtstat(const char *line, void *user_data)
{
    (void)user_data;
    /* Format: +QMTSTAT: <client_idx>,<err_code> */
    int client_idx = -1;
    int err_code = 0;
    if (sscanf(line, "+QMTSTAT: %d,%d", &client_idx, &err_code) >= 2) {
        ec600n_log("[EC600N MQTT] Connection lost/stat URC: client %d, err %d\r\n", client_idx, err_code);
        g_ec600n_mqtt.is_connected = false;
        g_ec600n_mqtt.is_opened = false;
        if (g_ec600n_mqtt.status_cb) {
            g_ec600n_mqtt.status_cb(false);
        }
    }
}

static void on_urc_qmtrecv(const char *line, void *user_data)
{
    (void)user_data;
    /* Formats:
     * 1. +QMTRECV: <client_idx>,<msgid>,"<topic>",<len>,"<payload>"
     * 2. +QMTRECV: <client_idx>,<msgid>,"<topic>","<payload>"
     */
    char topic[128] = {0};
    const char *first_quote = strchr(line, '\"');
    if (!first_quote) return;

    const char *second_quote = strchr(first_quote + 1, '\"');
    if (!second_quote) return;

    size_t topic_len = second_quote - (first_quote + 1);
    if (topic_len >= sizeof(topic)) topic_len = sizeof(topic) - 1;
    strncpy(topic, first_quote + 1, topic_len);
    topic[topic_len] = '\0';

    /* Priority 1: Check for JSON payload enclosed in '{' ... '}' */
    const char *json_start = strchr(second_quote + 1, '{');
    const char *json_end = strrchr(second_quote + 1, '}');
    if (json_start && json_end && json_end >= json_start) {
        size_t payload_len = (json_end - json_start) + 1;
        if (g_ec600n_mqtt.recv_cb) {
            g_ec600n_mqtt.recv_cb(topic, (const uint8_t *)json_start, (uint16_t)payload_len);
        }
        return;
    }

    /* Priority 2: Parse payload between quotes after topic */
    const char *remainder = second_quote + 1;
    const char *third_quote = strchr(remainder, '\"');
    if (third_quote) {
        const char *fourth_quote = strrchr(third_quote + 1, '\"');
        if (fourth_quote && fourth_quote > third_quote) {
            size_t payload_len = fourth_quote - (third_quote + 1);
            if (g_ec600n_mqtt.recv_cb) {
                g_ec600n_mqtt.recv_cb(topic, (const uint8_t *)(third_quote + 1), (uint16_t)payload_len);
            }
            return;
        }
    }

    /* Priority 3: Fallback if payload length is specified: +QMTRECV: <id>,<msgid>,"<topic>",<len>,"<payload>" */
    const char *comma = strchr(remainder, ',');
    if (comma) {
        uint16_t plen = (uint16_t)atoi(comma + 1);
        const char *p_quote = strchr(comma + 1, '\"');
        if (p_quote && g_ec600n_mqtt.recv_cb) {
            g_ec600n_mqtt.recv_cb(topic, (const uint8_t *)(p_quote + 1), plen);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Initialization                                                             */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_mqtt_init(void)
{
    memset(&g_ec600n_mqtt, 0, sizeof(ec600n_mqtt_ctx_t));
    g_ec600n_mqtt.next_pub_msgid = 1;
    g_ec600n_mqtt.next_sub_msgid = 1;

    /* Register URC dispatchers */
    ec600n_parser_register_urc("+QMTOPEN:", on_urc_qmtopen, NULL);
    ec600n_parser_register_urc("+QMTCONN:", on_urc_qmtconn, NULL);
    ec600n_parser_register_urc("+QMTPUBEX:", on_urc_qmtpubex, NULL);
    ec600n_parser_register_urc("+QMTSUB:", on_urc_qmtsub, NULL);
    ec600n_parser_register_urc("+QMTSTAT:", on_urc_qmtstat, NULL);
    ec600n_parser_register_urc("+QMTRECV:", on_urc_qmtrecv, NULL);

    return EC600N_OK;
}

/* -------------------------------------------------------------------------- */
/* TLS & MQTT Configuration (Section 5 & 6)                                   */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_mqtt_cfg_tls(uint8_t ssl_ctx, uint8_t version, uint8_t sni, uint8_t seclevel)
{
    char cmd[64];

    /* 1. SSL version (4 = TLS 1.2) */
    snprintf(cmd, sizeof(cmd), "AT+QSSLCFG=\"sslversion\",%u,%u", (unsigned int)ssl_ctx, (unsigned int)version);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    /* 2. SNI Enable */
    snprintf(cmd, sizeof(cmd), "AT+QSSLCFG=\"sni\",%u,%u", (unsigned int)ssl_ctx, (unsigned int)sni);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    /* 3. Security Level (0 = no verify for test) */
    snprintf(cmd, sizeof(cmd), "AT+QSSLCFG=\"seclevel\",%u,%u", (unsigned int)ssl_ctx, (unsigned int)seclevel);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    return EC600N_OK;
}

ec600n_err_t ec600n_mqtt_cfg_params(uint8_t client_idx, uint8_t ssl_ctx, uint8_t version, uint8_t pdpcid, uint16_t keepalive)
{
    char cmd[64];

    /* 1. Enable SSL for MQTT client with context */
    snprintf(cmd, sizeof(cmd), "AT+QMTCFG=\"ssl\",%u,1,%u", (unsigned int)client_idx, (unsigned int)ssl_ctx);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    /* 2. MQTT Version (4 = 3.1.1) */
    snprintf(cmd, sizeof(cmd), "AT+QMTCFG=\"version\",%u,%u", (unsigned int)client_idx, (unsigned int)version);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    /* 3. PDP Context ID */
    snprintf(cmd, sizeof(cmd), "AT+QMTCFG=\"pdpcid\",%u,%u", (unsigned int)client_idx, (unsigned int)pdpcid);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    /* 4. Keepalive */
    snprintf(cmd, sizeof(cmd), "AT+QMTCFG=\"keepalive\",%u,%u", (unsigned int)client_idx, (unsigned int)keepalive);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    g_ec600n_mqtt.is_configured = true;
    return EC600N_OK;
}

ec600n_err_t ec600n_mqtt_cfg_will(uint8_t client_idx, const char *topic, const char *msg, uint8_t qos, uint8_t retain)
{
    if (topic == NULL || msg == NULL) return EC600N_ERR_PARAM;

    char cmd[256];
    snprintf(cmd, sizeof(cmd), "AT+QMTCFG=\"will\",%u,1,%u,%u,\"%s\",\"%s\"",
             (unsigned int)client_idx, (unsigned int)qos, (unsigned int)retain, topic, msg);
    if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_AT_ERROR;
    }

    return EC600N_OK;
}

/* -------------------------------------------------------------------------- */
/* Broker Connection & Login (Section 7 & 8)                                  */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_mqtt_client_open(uint8_t client_idx, const char *host, uint16_t port, uint32_t timeout_ms)
{
    if (host == NULL || port == 0) return EC600N_ERR_PARAM;

    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+QMTOPEN=%u,\"%s\",%u", (unsigned int)client_idx, host, (unsigned int)port);

    g_ec600n_mqtt.open_pending = true;
    g_ec600n_mqtt.open_result  = -1;
    g_ec600n_mqtt.is_opened    = false;

    ec600n_err_t ret = ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS);
    if (ret != EC600N_OK) {
        g_ec600n_mqtt.open_pending = false;
        return ret;
    }

    /* Wait for URC: +QMTOPEN: <client_idx>,<result> */
    uint32_t start = HAL_GetTick();
    while (g_ec600n_mqtt.open_pending) {
        ec600n_parser_process();

        if (HAL_GetTick() - start >= timeout_ms) {
            g_ec600n_mqtt.open_pending = false;
            ec600n_log("[EC600N MQTT] Timeout waiting for +QMTOPEN URC\r\n");
            return EC600N_ERR_TIMEOUT;
        }
    }

    return (g_ec600n_mqtt.open_result == 0) ? EC600N_OK : EC600N_ERR_MQTT;
}

ec600n_err_t ec600n_mqtt_client_conn(uint8_t client_idx, const char *client_id, const char *user, const char *pwd, uint32_t timeout_ms)
{
    if (client_id == NULL) return EC600N_ERR_PARAM;

    char cmd[160];
    if (user != NULL && strlen(user) > 0) {
        snprintf(cmd, sizeof(cmd), "AT+QMTCONN=%u,\"%s\",\"%s\",\"%s\"",
                 (unsigned int)client_idx, client_id, user, pwd ? pwd : "");
    } else {
        snprintf(cmd, sizeof(cmd), "AT+QMTCONN=%u,\"%s\"", (unsigned int)client_idx, client_id);
    }

    g_ec600n_mqtt.conn_pending = true;
    g_ec600n_mqtt.conn_result  = -1;
    g_ec600n_mqtt.conn_ret_code = -1;
    g_ec600n_mqtt.is_connected = false;

    ec600n_err_t ret = ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS);
    if (ret != EC600N_OK) {
        g_ec600n_mqtt.conn_pending = false;
        return ret;
    }

    /* Wait for URC: +QMTCONN: <client_idx>,<result>[,<ret_code>] */
    uint32_t start = HAL_GetTick();
    while (g_ec600n_mqtt.conn_pending) {
        ec600n_parser_process();

        if (HAL_GetTick() - start >= timeout_ms) {
            g_ec600n_mqtt.conn_pending = false;
            ec600n_log("[EC600N MQTT] Timeout waiting for +QMTCONN URC\r\n");
            return EC600N_ERR_TIMEOUT;
        }
    }

    return (g_ec600n_mqtt.conn_result == 0 && g_ec600n_mqtt.conn_ret_code == 0) ? EC600N_OK : EC600N_ERR_MQTT;
}

ec600n_err_t ec600n_mqtt_client_disc(uint8_t client_idx)
{
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+QMTDISC=%u", (unsigned int)client_idx);
    ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS);

    snprintf(cmd, sizeof(cmd), "AT+QMTCLOSE=%u", (unsigned int)client_idx);
    ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS);

    g_ec600n_mqtt.is_connected = false;
    g_ec600n_mqtt.is_opened    = false;

    return EC600N_OK;
}

bool ec600n_mqtt_is_connected(void)
{
    return g_ec600n_mqtt.is_connected;
}

/* -------------------------------------------------------------------------- */
/* Publish with QMTPUBEX (Section 9 & 14)                                     */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_mqtt_client_pub(uint8_t client_idx,
                                    const char *topic,
                                    const uint8_t *payload,
                                    uint16_t length,
                                    uint8_t qos,
                                    uint8_t retain,
                                    uint32_t timeout_ms)
{
    static uint8_t s_consec_pub_failures = 0;

    if (topic == NULL || payload == NULL || length == 0) {
        return EC600N_ERR_PARAM;
    }

    if (!g_ec600n_mqtt.is_connected) {
        return EC600N_ERR_NOT_READY;
    }

    if (g_ec600n_mqtt.pub_pending) {
        ec600n_log("[EC600N MQTT] Publish dropped: previous publish still pending\r\n");
        return EC600N_ERR_BUSY;
    }

    /* Drain any pending incoming UART URCs (+QMTRECV) before issuing AT+QMTPUBEX */
    ec600n_parser_process();

    ec600n_err_t ret = EC600N_ERR_TIMEOUT;

    for (uint8_t attempt = 0; attempt < 2; attempt++) {
        uint16_t msgid = (qos > 0) ? g_ec600n_mqtt.next_pub_msgid++ : 0;
        if (g_ec600n_mqtt.next_pub_msgid == 0) g_ec600n_mqtt.next_pub_msgid = 1;

        char cmd[160];
        snprintf(cmd, sizeof(cmd), "AT+QMTPUBEX=%u,%u,%u,%u,\"%s\",%u",
                 (unsigned int)client_idx, (unsigned int)msgid, (unsigned int)qos, (unsigned int)retain, topic, (unsigned int)length);

        g_ec600n_mqtt.pub_pending = true;
        g_ec600n_mqtt.pub_result  = -1;
        g_ec600n_mqtt.pub_msgid_expected = msgid;

        /* 1. Send AT+QMTPUBEX and wait for prompt '>' */
        ret = ec600n_parser_send_cmd(cmd, ">", NULL, 0, 3000);
        if (ret == EC600N_OK) {
            break;
        }

        g_ec600n_mqtt.pub_pending = false;
        ec600n_log("[EC600N MQTT] Prompt '>' not received for publish (err: %d, attempt %u/2)\r\n",
                   ret, (unsigned int)(attempt + 1));

        /* Send ESC (0x1B) + CRLF to abort any late/stuck data-entry prompt and flush AT line */
        const uint8_t esc_seq[3] = { 0x1B, '\r', '\n' };
        ec600n_parser_send_raw(esc_seq, sizeof(esc_seq), 200);

        uint32_t t_flush = HAL_GetTick();
        while (HAL_GetTick() - t_flush < 80) {
            ec600n_parser_process();
        }
    }

    if (ret != EC600N_OK) {
        if (++s_consec_pub_failures >= 3) {
            s_consec_pub_failures = 0;
            g_ec600n_mqtt.is_connected = false;
            if (g_ec600n_mqtt.status_cb) {
                g_ec600n_mqtt.status_cb(false);
            }
        }
        return ret;
    }

    /* 2. Send exactly length raw payload bytes */
    ret = ec600n_parser_send_raw(payload, length, 3000);
    if (ret != EC600N_OK) {
        g_ec600n_mqtt.pub_pending = false;
        return ret;
    }

    /* 3. Wait for URC: +QMTPUBEX: <client_idx>,<msgid>,<result> */
    uint32_t start = HAL_GetTick();
    while (g_ec600n_mqtt.pub_pending) {
        ec600n_parser_process();

        if (HAL_GetTick() - start >= timeout_ms) {
            g_ec600n_mqtt.pub_pending = false;
            ec600n_log("[EC600N MQTT] Timeout waiting for +QMTPUBEX ACK\r\n");
            if (++s_consec_pub_failures >= 3) {
                s_consec_pub_failures = 0;
                g_ec600n_mqtt.is_connected = false;
                if (g_ec600n_mqtt.status_cb) {
                    g_ec600n_mqtt.status_cb(false);
                }
            }
            return EC600N_ERR_TIMEOUT;
        }
    }

    if (g_ec600n_mqtt.pub_result == 0) {
        s_consec_pub_failures = 0;
        return EC600N_OK;
    }

    if (++s_consec_pub_failures >= 3) {
        s_consec_pub_failures = 0;
        g_ec600n_mqtt.is_connected = false;
        if (g_ec600n_mqtt.status_cb) {
            g_ec600n_mqtt.status_cb(false);
        }
    }
    return EC600N_ERR_MQTT;
}

/* -------------------------------------------------------------------------- */
/* Subscribe with QMTSUB (Section 10)                                         */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_mqtt_client_sub(uint8_t client_idx,
                                    const char *topic,
                                    uint8_t qos,
                                    uint32_t timeout_ms)
{
    if (topic == NULL) return EC600N_ERR_PARAM;

    if (!g_ec600n_mqtt.is_connected) {
        return EC600N_ERR_NOT_READY;
    }

    uint16_t msgid = g_ec600n_mqtt.next_sub_msgid++;
    if (g_ec600n_mqtt.next_sub_msgid == 0) g_ec600n_mqtt.next_sub_msgid = 1;

    char cmd[160];
    snprintf(cmd, sizeof(cmd), "AT+QMTSUB=%u,%u,\"%s\",%u",
             (unsigned int)client_idx, (unsigned int)msgid, topic, (unsigned int)qos);

    g_ec600n_mqtt.sub_pending = true;
    g_ec600n_mqtt.sub_result  = -1;
    g_ec600n_mqtt.sub_msgid_expected = msgid;

    ec600n_err_t ret = ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS);
    if (ret != EC600N_OK) {
        g_ec600n_mqtt.sub_pending = false;
        return ret;
    }

    /* Wait for URC: +QMTSUB: <client_idx>,<msgid>,<result>[,<granted_qos>] */
    uint32_t start = HAL_GetTick();
    while (g_ec600n_mqtt.sub_pending) {
        ec600n_parser_process();

        if (HAL_GetTick() - start >= timeout_ms) {
            g_ec600n_mqtt.sub_pending = false;
            ec600n_log("[EC600N MQTT] Timeout waiting for +QMTSUB ACK\r\n");
            return EC600N_ERR_TIMEOUT;
        }
    }

    return (g_ec600n_mqtt.sub_result == 0) ? EC600N_OK : EC600N_ERR_MQTT;
}

/* -------------------------------------------------------------------------- */
/* Callback Configuration                                                     */
/* -------------------------------------------------------------------------- */
void ec600n_mqtt_set_recv_cb(ec600n_mqtt_recv_cb_t cb)
{
    g_ec600n_mqtt.recv_cb = cb;
}

void ec600n_mqtt_set_status_cb(ec600n_mqtt_status_cb_t cb)
{
    g_ec600n_mqtt.status_cb = cb;
}
