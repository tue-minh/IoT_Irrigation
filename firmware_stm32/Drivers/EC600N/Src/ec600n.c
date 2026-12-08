/**
  ******************************************************************************
  * @file    ec600n.c
  * @brief   Implementation of Quectel EC600N state machine, boot sequence,
  *          and high-level APIs as specified in TESTED_EC600N_DEBUG.md.
  ******************************************************************************
  */

#include "ec600n.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

ec600n_device_t g_ec600n_dev;

static uint32_t s_state_timer = 0;
static uint32_t s_last_csq_tick = 0;
static uint8_t  s_at_retry_count = 0;
static bool     s_need_reset_alert = false;
static uint8_t  s_pdp_fail_count = 0;
static uint8_t  s_reconnect_fail_cycles = 0;
static uint8_t  s_error_cycles = 0;
static uint8_t  s_ready_csq_fails = 0;
static uint32_t s_last_auto_soft_reset_tick = 0;
static uint32_t s_last_poll_tick = 0;

/* -------------------------------------------------------------------------- */
/* State Names for Debug Logging                                              */
/* -------------------------------------------------------------------------- */
const char* EC600N_GetStateName(ec600n_state_t state)
{
    switch (state) {
        case EC600N_STATE_UNINITIALIZED:       return "UNINITIALIZED";
        case EC600N_STATE_BOOT_WAIT:           return "BOOT_WAIT";
        case EC600N_STATE_AT_CHECK:            return "AT_CHECK";
        case EC600N_STATE_ECHO_OFF:            return "ECHO_OFF";
        case EC600N_STATE_CMEE_CONFIG:         return "CMEE_CONFIG";
        case EC600N_STATE_GET_INFO:            return "GET_INFO";
        case EC600N_STATE_CHECK_SIM:           return "CHECK_SIM";
        case EC600N_STATE_CHECK_SIGNAL:        return "CHECK_SIGNAL";
        case EC600N_STATE_WAIT_NETWORK:        return "WAIT_NETWORK";
        case EC600N_STATE_CHECK_ATTACH:        return "CHECK_ATTACH";
        case EC600N_STATE_CONFIG_APN:          return "CONFIG_APN";
        case EC600N_STATE_ACTIVATE_PDP:        return "ACTIVATE_PDP";
        case EC600N_STATE_CHECK_IP:            return "CHECK_IP";
        case EC600N_STATE_CONFIG_TLS:          return "CONFIG_TLS";
        case EC600N_STATE_CONFIG_MQTT:         return "CONFIG_MQTT";
        case EC600N_STATE_MQTT_OPEN:           return "MQTT_OPEN";
        case EC600N_STATE_MQTT_CONNECT:        return "MQTT_CONNECT";
        case EC600N_STATE_MQTT_SUBSCRIBE:      return "MQTT_SUBSCRIBE";
        case EC600N_STATE_MQTT_PUBLISH_TEST:   return "MQTT_PUBLISH_TEST";
        case EC600N_STATE_READY:               return "READY";
        case EC600N_STATE_DISCONNECTED:        return "DISCONNECTED";
        case EC600N_STATE_RECONNECT_WAIT:      return "RECONNECT_WAIT";
        case EC600N_STATE_ERROR:               return "ERROR";
        default:                               return "UNKNOWN";
    }
}

static void transition_to_state(ec600n_state_t new_state)
{
    ec600n_log("[EC600N] State: %s -> %s\r\n",
               EC600N_GetStateName(g_ec600n_dev.state),
               EC600N_GetStateName(new_state));
    g_ec600n_dev.state = new_state;
    s_state_timer = HAL_GetTick();
    s_last_poll_tick = 0;
}

static void pump_parser_ms(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms) {
        ec600n_parser_process();
    }
}

static void send_modem_escape_sequence(bool include_plus_escape)
{
    const uint8_t esc_crlf[3] = { 0x1B, '\r', '\n' };
    (void)ec600n_parser_send_raw(esc_crlf, sizeof(esc_crlf), 200);
    pump_parser_ms(50U);

    if (include_plus_escape) {
        /* Standard 3GPP/Quectel +++ guard-time escape from Data/Transparent mode */
        pump_parser_ms(1050U);
        const uint8_t plus_seq[3] = { '+', '+', '+' };
        (void)ec600n_parser_send_raw(plus_seq, sizeof(plus_seq), 200);
        pump_parser_ms(1050U);
        const uint8_t crlf[2] = { '\r', '\n' };
        (void)ec600n_parser_send_raw(crlf, sizeof(crlf), 200);
        pump_parser_ms(50U);
    }

    g_ec600n_parser.line_len = 0;
    g_ec600n_parser.waiting_response = false;
}

static void reset_rf_stack(void)
{
    ec600n_log("[EC600N] Cycling RF stack (AT+CFUN=0 -> AT+CFUN=1)...\r\n");
    (void)ec600n_parser_send_cmd("AT+CFUN=0", "OK", NULL, 0, 5000);
    pump_parser_ms(1500U);
    (void)ec600n_parser_send_cmd("AT+CFUN=1", "OK", NULL, 0, 5000);
    pump_parser_ms(1000U);
}

static void close_mqtt_socket_clean(void)
{
    ec600n_parser_send_cmd("AT+QMTDISC=1", "OK", NULL, 0, 1000);
    ec600n_parser_send_cmd("AT+QMTCLOSE=1", "OK", NULL, 0, 1000);
    g_ec600n_mqtt.is_connected = false;
    g_ec600n_mqtt.is_opened    = false;
}

static void on_mqtt_connection_status(bool connected)
{
    if (!connected && g_ec600n_dev.state == EC600N_STATE_READY) {
        transition_to_state(EC600N_STATE_DISCONNECTED);
    }
}

/* -------------------------------------------------------------------------- */
/* Device Information Query (Step 2 & ATI)                                    */
/* -------------------------------------------------------------------------- */
static void query_device_info(void)
{
    char resp[160];

    /* ATI: Model & Firmware revision */
    if (ec600n_parser_send_cmd("ATI", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *line = strtok(resp, "\r\n");
        while (line) {
            if (strstr(line, "Quectel") || strstr(line, "EC600")) {
                strncpy(g_ec600n_dev.info.model, line, sizeof(g_ec600n_dev.info.model) - 1);
            } else if (strncmp(line, "Revision:", 9) == 0) {
                strncpy(g_ec600n_dev.info.fw_rev, line + 10, sizeof(g_ec600n_dev.info.fw_rev) - 1);
            }
            line = strtok(NULL, "\r\n");
        }
    }

    /* AT+GSN: IMEI */
    if (ec600n_parser_send_cmd("AT+GSN", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *p = strtok(resp, "\r\n");
        while (p) {
            if (strlen(p) >= 14 && strlen(p) <= 17 && strspn(p, "0123456789") == strlen(p)) {
                strncpy(g_ec600n_dev.info.imei, p, sizeof(g_ec600n_dev.info.imei) - 1);
                break;
            }
            p = strtok(NULL, "\r\n");
        }
    }

    /* AT+CIMI: IMSI */
    if (ec600n_parser_send_cmd("AT+CIMI", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *p = strtok(resp, "\r\n");
        while (p) {
            if (strlen(p) >= 14 && strlen(p) <= 16 && strspn(p, "0123456789") == strlen(p)) {
                strncpy(g_ec600n_dev.info.imsi, p, sizeof(g_ec600n_dev.info.imsi) - 1);
                break;
            }
            p = strtok(NULL, "\r\n");
        }
    }

    /* AT+QCCID: ICCID */
    if (ec600n_parser_send_cmd("AT+QCCID", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *p = strstr(resp, "+QCCID: ");
        if (p) {
            p += 8;
            char *end = strpbrk(p, "\r\n");
            if (end) *end = '\0';
            strncpy(g_ec600n_dev.info.iccid, p, sizeof(g_ec600n_dev.info.iccid) - 1);
        }
    }

    ec600n_log("[EC600N] Model: %s | FW: %s | IMEI: %s | ICCID: %s\r\n",
               g_ec600n_dev.info.model,
               g_ec600n_dev.info.fw_rev,
               g_ec600n_dev.info.imei,
               g_ec600n_dev.info.iccid);
}

/* -------------------------------------------------------------------------- */
/* Signal Quality Query (Step 4 & CSQ)                                        */
/* -------------------------------------------------------------------------- */
static bool query_signal_quality(void)
{
    char resp[64];
    if (ec600n_parser_send_cmd("AT+CSQ", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *p = strstr(resp, "+CSQ: ");
        if (p) {
            uint8_t rssi = 99, ber = 99;
            if (sscanf(p + 6, "%hhu,%hhu", &rssi, &ber) >= 1) {
                g_ec600n_dev.net_info.signal.rssi = rssi;
                g_ec600n_dev.net_info.signal.ber  = ber;

                if (rssi == 99) {
                    g_ec600n_dev.net_info.signal.rssi_dbm = 0;
                    g_ec600n_dev.net_info.signal.bars = 0;
                } else {
                    g_ec600n_dev.net_info.signal.rssi_dbm = -113 + (rssi * 2);
                    if (rssi >= 20)      g_ec600n_dev.net_info.signal.bars = 5;
                    else if (rssi >= 15) g_ec600n_dev.net_info.signal.bars = 4;
                    else if (rssi >= 10) g_ec600n_dev.net_info.signal.bars = 3;
                    else if (rssi >= 5)  g_ec600n_dev.net_info.signal.bars = 2;
                    else if (rssi > 0)   g_ec600n_dev.net_info.signal.bars = 1;
                    else                 g_ec600n_dev.net_info.signal.bars = 0;
                }

                ec600n_log("[EC600N] Signal: CSQ=%u (RSSI=%d dBm, Bars=%u/5)\r\n",
                           rssi,
                           g_ec600n_dev.net_info.signal.rssi_dbm,
                           g_ec600n_dev.net_info.signal.bars);
                return true;
            }
        }
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/* Network Registration & Attach Queries (Step 5 & 6)                         */
/* -------------------------------------------------------------------------- */
static bool query_network_registration(void)
{
    char resp[64];
    if (ec600n_parser_send_cmd("AT+CEREG?", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *p = strstr(resp, "+CEREG: ");
        if (p) {
            int n = 0, stat = 0;
            if (sscanf(p + 8, "%d,%d", &n, &stat) == 2 || sscanf(p + 8, "%d", &stat) == 1) {
                if (stat == 1) {
                    g_ec600n_dev.net_info.status = EC600N_NET_REGISTERED_HOME;
                    return true;
                } else if (stat == 5) {
                    g_ec600n_dev.net_info.status = EC600N_NET_REGISTERED_ROAMING;
                    return true;
                } else {
                    g_ec600n_dev.net_info.status = EC600N_NET_SEARCHING;
                }
            }
        }
    }
    return false;
}

static bool query_operator_name(void)
{
    char resp[64];
    if (ec600n_parser_send_cmd("AT+COPS?", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *q1 = strchr(resp, '\"');
        if (q1) {
            char *q2 = strchr(q1 + 1, '\"');
            if (q2) {
                size_t len = q2 - (q1 + 1);
                if (len >= sizeof(g_ec600n_dev.net_info.operator_name)) {
                    len = sizeof(g_ec600n_dev.net_info.operator_name) - 1;
                }
                strncpy(g_ec600n_dev.net_info.operator_name, q1 + 1, len);
                g_ec600n_dev.net_info.operator_name[len] = '\0';
                return true;
            }
        }
    }
    return false;
}

static bool query_attach_status(void)
{
    char resp[64];
    if (ec600n_parser_send_cmd("AT+CGATT?", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        if (strstr(resp, "+CGATT: 1")) {
            return true;
        }
    }
    return false;
}

static bool is_valid_ipv4_str(const char *ip)
{
    if (ip == NULL || strlen(ip) < 7) return false;
    if (strcmp(ip, "0.0.0.0") == 0) return false;
    uint8_t dots = 0;
    for (const char *p = ip; *p; p++) {
        if (*p == '.') dots++;
        else if (*p < '0' || *p > '9') return false;
    }
    return (dots == 3);
}

/* -------------------------------------------------------------------------- */
/* IP Query (Step 9 & QIACT?/CGPADDR)                                         */
/* -------------------------------------------------------------------------- */
static bool query_pdp_ip(void)
{
    char resp[128];
    g_ec600n_dev.net_info.ip_address[0] = '\0';

    /* 1. Try AT+QIACT? */
    if (ec600n_parser_send_cmd("AT+QIACT?", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *q1 = strchr(resp, '\"');
        if (q1) {
            char *q2 = strchr(q1 + 1, '\"');
            if (q2) {
                size_t len = (size_t)(q2 - (q1 + 1));
                if (len >= sizeof(g_ec600n_dev.net_info.ip_address)) {
                    len = sizeof(g_ec600n_dev.net_info.ip_address) - 1;
                }
                char tmp[20] = {0};
                memcpy(tmp, q1 + 1, len);
                tmp[len] = '\0';
                if (is_valid_ipv4_str(tmp)) {
                    strcpy(g_ec600n_dev.net_info.ip_address, tmp);
                    return true;
                }
            }
        }
    }

    /* 2. Fallback: AT+CGPADDR=1 */
    if (ec600n_parser_send_cmd("AT+CGPADDR=1", "OK", resp, sizeof(resp), EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
        char *q1 = strchr(resp, '\"');
        if (q1) {
            char *q2 = strchr(q1 + 1, '\"');
            if (q2) {
                size_t len = (size_t)(q2 - (q1 + 1));
                if (len >= sizeof(g_ec600n_dev.net_info.ip_address)) {
                    len = sizeof(g_ec600n_dev.net_info.ip_address) - 1;
                }
                char tmp[20] = {0};
                memcpy(tmp, q1 + 1, len);
                tmp[len] = '\0';
                if (is_valid_ipv4_str(tmp)) {
                    strcpy(g_ec600n_dev.net_info.ip_address, tmp);
                    return true;
                }
            }
        }
    }

    return false;
}

/* -------------------------------------------------------------------------- */
/* Subscription Management                                                    */
/* -------------------------------------------------------------------------- */
static void resubscribe_all_topics(void)
{
    /* Always subscribe Command and Config topics from README_FIRMWARE_MQTT.md (QoS 1) */
    ec600n_log("[EC600N] Subscribing Command topic '%s' (QoS 1)...\r\n", EC600N_TOPIC_COMMAND);
    ec600n_mqtt_client_sub(EC600N_MQTT_CLIENT_IDX, EC600N_TOPIC_COMMAND, 1, EC600N_MQTT_SUB_TIMEOUT_MS);

    ec600n_log("[EC600N] Subscribing Config topic '%s' (QoS 1)...\r\n", EC600N_TOPIC_CONFIG);
    ec600n_mqtt_client_sub(EC600N_MQTT_CLIENT_IDX, EC600N_TOPIC_CONFIG, 1, EC600N_MQTT_SUB_TIMEOUT_MS);

    /* Allow broker retained /config message (+QMTRECV) to arrive before starting publish */
    uint32_t wait_retained = HAL_GetTick();
    while (HAL_GetTick() - wait_retained < 350) {
        ec600n_parser_process();
    }

    /* Subscribe all application-registered topics */
    for (uint8_t i = 0; i < g_ec600n_dev.sub_count; i++) {
        if (g_ec600n_dev.sub_topics[i].active) {
            if (strcmp(g_ec600n_dev.sub_topics[i].topic, EC600N_TOPIC_COMMAND) == 0 ||
                strcmp(g_ec600n_dev.sub_topics[i].topic, EC600N_TOPIC_CONFIG) == 0) {
                continue;
            }
            ec600n_log("[EC600N] Subscribing topic '%s' (QoS %u)...\r\n",
                       g_ec600n_dev.sub_topics[i].topic,
                       g_ec600n_dev.sub_topics[i].qos);
            ec600n_mqtt_client_sub(EC600N_MQTT_CLIENT_IDX,
                                  g_ec600n_dev.sub_topics[i].topic,
                                  g_ec600n_dev.sub_topics[i].qos,
                                  EC600N_MQTT_SUB_TIMEOUT_MS);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* High-Level Primary API (Section 12)                                        */
/* -------------------------------------------------------------------------- */
void EC600N_Init(void)
{
    /* Preserve previously registered callback and subscriptions across Init */
    ec600n_mqtt_recv_cb_t saved_mqtt_cb = g_ec600n_dev.mqtt_recv_cb;
    uint8_t               saved_sub_cnt = g_ec600n_dev.sub_count;
    ec600n_sub_entry_t    saved_sub_topics[EC600N_MAX_SUB_TOPICS];
    memcpy(saved_sub_topics, g_ec600n_dev.sub_topics, sizeof(saved_sub_topics));

    memset(&g_ec600n_dev, 0, sizeof(ec600n_device_t));
    g_ec600n_dev.huart = &huart1;
    g_ec600n_dev.mqtt_recv_cb = saved_mqtt_cb;
    g_ec600n_dev.sub_count    = saved_sub_cnt;
    memcpy(g_ec600n_dev.sub_topics, saved_sub_topics, sizeof(saved_sub_topics));

    ec600n_log("\r\n==============================================\r\n");
    ec600n_log("   Quectel EC600N Driver (TESTED_EC600N_DEBUG)  \r\n");
    ec600n_log("==============================================\r\n");

    /* 1. Low-level UART & DMA initialization */
    ec600n_uart_init(&huart1);

    /* 2. Parser initialization */
    ec600n_parser_init();

    /* 3. MQTT Client initialization */
    ec600n_mqtt_init();
    ec600n_mqtt_set_status_cb(on_mqtt_connection_status);

    /* Restore MQTT receive callback in mqtt submodule */
    if (saved_mqtt_cb) {
        ec600n_mqtt_set_recv_cb(saved_mqtt_cb);
    }

    /* 4. Start state machine at BOOT_WAIT */
    s_at_retry_count = 0;
    s_need_reset_alert = false;
    s_pdp_fail_count = 0;
    s_reconnect_fail_cycles = 0;
    s_error_cycles = 0;
    s_ready_csq_fails = 0;
    transition_to_state(EC600N_STATE_BOOT_WAIT);
}

void EC600N_Process(void)
{
    /* Always drain UART ring buffer and handle URCs */
    ec600n_parser_process();

    switch (g_ec600n_dev.state) {
        case EC600N_STATE_UNINITIALIZED:
            break;

        /* Bước 1: Chờ module khởi động */
        case EC600N_STATE_BOOT_WAIT:
            if (HAL_GetTick() - s_state_timer >= EC600N_BOOT_WAIT_MS) {
                transition_to_state(EC600N_STATE_AT_CHECK);
            }
            break;

        /* Bước 2: AT Handshake (AT -> OK) */
        case EC600N_STATE_AT_CHECK:
            if (s_last_poll_tick != 0U && (HAL_GetTick() - s_last_poll_tick < 300U)) {
                break;
            }
            s_last_poll_tick = HAL_GetTick();
            if (ec600n_parser_send_cmd("AT", "OK", NULL, 0, 1000) == EC600N_OK) {
                s_at_retry_count = 0;
                transition_to_state(EC600N_STATE_ECHO_OFF);
            } else {
                s_at_retry_count++;
                if (s_at_retry_count == 3U || s_at_retry_count == 7U) {
                    ec600n_log("[EC600N] AT no response -> sending escape sequence (0x1B / +++)...\r\n");
                    send_modem_escape_sequence(true);
                } else if (s_at_retry_count == 5U) {
                    ec600n_log("[EC600N] AT no response -> recovering USART1 & DMA...\r\n");
                    (void)ec600n_uart_recover();
                }
                if (s_at_retry_count >= 10U) {
                    ec600n_log("[EC600N] AT handshake failed after 10 attempts!\r\n");
                    transition_to_state(EC600N_STATE_ERROR);
                }
            }
            break;

        /* Disable Echo (ATE0) */
        case EC600N_STATE_ECHO_OFF:
            if (ec600n_parser_send_cmd("ATE0", "OK", NULL, 0, 1000) == EC600N_OK) {
                transition_to_state(EC600N_STATE_CMEE_CONFIG);
            } else {
                transition_to_state(EC600N_STATE_AT_CHECK);
            }
            break;

        /* Enable verbose error reporting (AT+CMEE=2) & Automatic Network Time Sync (AT+CTZU=3) */
        case EC600N_STATE_CMEE_CONFIG:
            ec600n_parser_send_cmd("AT+CMEE=2", "OK", NULL, 0, 1000);
            ec600n_parser_send_cmd("AT+CTZU=3", "OK", NULL, 0, 1000);
            transition_to_state(EC600N_STATE_GET_INFO);
            break;

        /* Read Module metadata (ATI, AT+GSN, AT+CIMI, AT+QCCID) */
        case EC600N_STATE_GET_INFO:
            query_device_info();
            transition_to_state(EC600N_STATE_CHECK_SIM);
            break;

        /* Bước 3: Kiểm tra SIM bằng AT+CPIN? */
        case EC600N_STATE_CHECK_SIM: {
            if (s_last_poll_tick != 0U && (HAL_GetTick() - s_last_poll_tick < 1000U)) {
                break;
            }
            s_last_poll_tick = HAL_GetTick();
            char resp[64];
            if (ec600n_parser_send_cmd("AT+CPIN?", "OK", resp, sizeof(resp), 2000) == EC600N_OK) {
                if (strstr(resp, "+CPIN: READY")) {
                    g_ec600n_dev.sim_status = EC600N_SIM_READY;
                    ec600n_log("[EC600N] SIM Card: READY\r\n");
                    transition_to_state(EC600N_STATE_CHECK_SIGNAL);
                    break;
                }
                g_ec600n_dev.sim_status = EC600N_SIM_ERROR;
                ec600n_log("[EC600N] SIM Card Not Ready: %s\r\n", resp);
            }
            if (HAL_GetTick() - s_state_timer >= 15000U) {
                ec600n_log("[EC600N] SIM check timeout!\r\n");
                transition_to_state(EC600N_STATE_ERROR);
            }
            break;
        }

        /* Bước 4: Kiểm tra sóng bằng AT+CSQ */
        case EC600N_STATE_CHECK_SIGNAL:
            if (s_last_poll_tick != 0U && (HAL_GetTick() - s_last_poll_tick < 500U)) {
                break;
            }
            s_last_poll_tick = HAL_GetTick();
            if (query_signal_quality()) {
                transition_to_state(EC600N_STATE_WAIT_NETWORK);
            } else if (HAL_GetTick() - s_state_timer >= 10000U) {
                ec600n_log("[EC600N] Signal check timeout!\r\n");
                transition_to_state(EC600N_STATE_ERROR);
            }
            break;

        /* Bước 5: Chờ đăng ký mạng bằng AT+CEREG? */
        case EC600N_STATE_WAIT_NETWORK:
            if (s_last_poll_tick != 0U && (HAL_GetTick() - s_last_poll_tick < 1000U)) {
                break;
            }
            s_last_poll_tick = HAL_GetTick();
            if (query_network_registration()) {
                query_operator_name();
                ec600n_log("[EC600N] 4G LTE Network Registered: %s\r\n",
                           g_ec600n_dev.net_info.operator_name[0] ? g_ec600n_dev.net_info.operator_name : "Home");
                transition_to_state(EC600N_STATE_CHECK_ATTACH);
            } else if (HAL_GetTick() - s_state_timer >= EC600N_NET_REG_TIMEOUT_MS) {
                ec600n_log("[EC600N] Network registration timeout!\r\n");
                reset_rf_stack();
                transition_to_state(EC600N_STATE_ERROR);
            }
            break;

        /* Bước 6: Kiểm tra attach bằng AT+CGATT? */
        case EC600N_STATE_CHECK_ATTACH:
            if (s_last_poll_tick != 0U && (HAL_GetTick() - s_last_poll_tick < 1000U)) {
                break;
            }
            s_last_poll_tick = HAL_GetTick();
            if (query_attach_status()) {
                ec600n_log("[EC600N] GPRS/LTE Attached (+CGATT: 1)\r\n");
                transition_to_state(EC600N_STATE_CONFIG_APN);
            } else if (HAL_GetTick() - s_state_timer >= 15000U) {
                transition_to_state(EC600N_STATE_WAIT_NETWORK);
            }
            break;

        /* Bước 7: Cấu hình APN (AT+QICSGP=1,1,"m-wap","","",0) */
        case EC600N_STATE_CONFIG_APN: {
            /* If PDP context is already active (e.g. module remained powered when STM32 rebooted), reuse it! */
            if (query_pdp_ip()) {
                ec600n_log("[EC600N] PDP context already active (IP: %s), skipping APN config\r\n",
                           g_ec600n_dev.net_info.ip_address);
                transition_to_state(EC600N_STATE_CONFIG_TLS);
                break;
            }

            char cmd[128];
            snprintf(cmd, sizeof(cmd), "AT+QICSGP=%u,1,\"%s\",\"%s\",\"%s\",%u",
                     (unsigned int)EC600N_PDP_CONTEXT_ID,
                     EC600N_APN,
                     EC600N_APN_USER,
                     EC600N_APN_PWD,
                     (unsigned int)EC600N_APN_AUTH);
            if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS) == EC600N_OK) {
                ec600n_log("[EC600N] APN configured (%s)\r\n", EC600N_APN);
                transition_to_state(EC600N_STATE_ACTIVATE_PDP);
            } else {
                /* Even if AT+QICSGP errors, check if PDP is already active before failing */
                if (query_pdp_ip()) {
                    transition_to_state(EC600N_STATE_CONFIG_TLS);
                } else {
                    transition_to_state(EC600N_STATE_ERROR);
                }
            }
            break;
        }

        /* Bước 8: Kích hoạt PDP bằng AT+QIACT=1 */
        case EC600N_STATE_ACTIVATE_PDP: {
            if (query_pdp_ip()) {
                s_pdp_fail_count = 0;
                ec600n_log("[EC600N] PDP already active (IP: %s)\r\n", g_ec600n_dev.net_info.ip_address);
                transition_to_state(EC600N_STATE_CONFIG_TLS);
                break;
            }
            char cmd[128];
            if (s_pdp_fail_count == 2U) {
                reset_rf_stack();
            }
            if (s_pdp_fail_count > 0) {
                /* Deactivate zombie PDP context & re-apply MobiFone APN before retrying QIACT */
                snprintf(cmd, sizeof(cmd), "AT+QIDEACT=%u", (unsigned int)EC600N_PDP_CONTEXT_ID);
                ec600n_parser_send_cmd(cmd, "OK", NULL, 0, 5000);
                snprintf(cmd, sizeof(cmd), "AT+QICSGP=%u,1,\"%s\",\"%s\",\"%s\",%u",
                         (unsigned int)EC600N_PDP_CONTEXT_ID,
                         EC600N_APN,
                         EC600N_APN_USER,
                         EC600N_APN_PWD,
                         (unsigned int)EC600N_APN_AUTH);
                ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_CMD_TIMEOUT_MS);
            }
            snprintf(cmd, sizeof(cmd), "AT+QIACT=%u", (unsigned int)EC600N_PDP_CONTEXT_ID);
            ec600n_log("[EC600N] Activating PDP context...\r\n");
            if (ec600n_parser_send_cmd(cmd, "OK", NULL, 0, EC600N_PDP_ACT_TIMEOUT_MS) == EC600N_OK || query_pdp_ip()) {
                s_pdp_fail_count = 0;
                transition_to_state(EC600N_STATE_CHECK_IP);
            } else {
                s_pdp_fail_count++;
                ec600n_log("[EC600N] PDP activation failed (attempt %u/3)\r\n", (unsigned int)s_pdp_fail_count);
                if (s_pdp_fail_count >= 3U) {
                    s_pdp_fail_count = 0;
                    transition_to_state(EC600N_STATE_ERROR);
                } else {
                    transition_to_state(EC600N_STATE_DISCONNECTED);
                }
            }
            break;
        }

        /* Bước 9: Kiểm tra IP bằng AT+QIACT? hoặc AT+CGPADDR=1 */
        case EC600N_STATE_CHECK_IP:
            if (query_pdp_ip()) {
                ec600n_log("[EC600N] PDP Active! Assigned IP: %s\r\n", g_ec600n_dev.net_info.ip_address);
                /* Tự động kích hoạt đồng bộ giờ NTP qua mạng 4G */
                ec600n_sync_ntp(&g_ec600n_dev, "pool.ntp.org");
                transition_to_state(EC600N_STATE_CONFIG_TLS);
            } else {
                transition_to_state(EC600N_STATE_ACTIVATE_PDP);
            }
            break;

        /* Bước 10: Cấu hình TLS (Section 5) */
        case EC600N_STATE_CONFIG_TLS:
            if (ec600n_mqtt_cfg_tls(EC600N_SSL_CTX_ID,
                                    EC600N_SSL_VERSION,
                                    EC600N_SSL_SNI,
                                    EC600N_SSL_SECLEVEL) == EC600N_OK) {
                ec600n_log("[EC600N] TLS 1.2 configured (Context %u)\r\n", EC600N_SSL_CTX_ID);
                transition_to_state(EC600N_STATE_CONFIG_MQTT);
            } else {
                transition_to_state(EC600N_STATE_ERROR);
            }
            break;

        /* Bước 11: Cấu hình MQTT (Section 6 & README_FIRMWARE_MQTT.md LWT) */
        case EC600N_STATE_CONFIG_MQTT:
            /* Ensure any leftover/half-open MQTT socket is closed cleanly */
            close_mqtt_socket_clean();

            if (ec600n_mqtt_cfg_params(EC600N_MQTT_CLIENT_IDX,
                                       EC600N_SSL_CTX_ID,
                                       EC600N_MQTT_VERSION,
                                       EC600N_PDP_CONTEXT_ID,
                                       EC600N_MQTT_KEEPALIVE_SEC) == EC600N_OK) {
                ec600n_log("[EC600N] MQTT Client %u configured (SSL enabled, Keepalive %us)\r\n",
                           EC600N_MQTT_CLIENT_IDX, EC600N_MQTT_KEEPALIVE_SEC);

                /* Configure Last Will and Testament (LWT) on status topic: 'offline', QoS 1, retain 1 */
                ec600n_mqtt_cfg_will(EC600N_MQTT_CLIENT_IDX, EC600N_TOPIC_STATUS, "offline", 1, 1);
                ec600n_log("[EC600N] MQTT LWT configured: '%s' -> 'offline' (QoS 1, retain 1)\r\n",
                           EC600N_TOPIC_STATUS);

                transition_to_state(EC600N_STATE_MQTT_OPEN);
            } else {
                transition_to_state(EC600N_STATE_ERROR);
            }
            break;

        /* Bước 12: Mở kết nối broker bằng AT+QMTOPEN (Section 7) */
        case EC600N_STATE_MQTT_OPEN:
            ec600n_log("[EC600N] Connecting to MQTT broker '%s:%u'...\r\n",
                       EC600N_MQTT_BROKER_HOST, EC600N_MQTT_BROKER_PORT);
            if (ec600n_mqtt_client_open(EC600N_MQTT_CLIENT_IDX,
                                        EC600N_MQTT_BROKER_HOST,
                                        EC600N_MQTT_BROKER_PORT,
                                        EC600N_MQTT_OPEN_TIMEOUT_MS) == EC600N_OK) {
                transition_to_state(EC600N_STATE_MQTT_CONNECT);
            } else {
                ec600n_log("[EC600N] Failed to open MQTT broker, cleaning socket...\r\n");
                close_mqtt_socket_clean();
                transition_to_state(EC600N_STATE_DISCONNECTED);
            }
            break;

        /* Bước 13: Đăng nhập bằng AT+QMTCONN (Section 8) */
        case EC600N_STATE_MQTT_CONNECT:
            ec600n_log("[EC600N] Logging in as client '%s'...\r\n", EC600N_MQTT_CLIENT_ID);
            if (ec600n_mqtt_client_conn(EC600N_MQTT_CLIENT_IDX,
                                        EC600N_MQTT_CLIENT_ID,
                                        EC600N_MQTT_USERNAME,
                                        EC600N_MQTT_PASSWORD,
                                        EC600N_MQTT_CONN_TIMEOUT_MS) == EC600N_OK) {
                /* Reset progressive backoff */
                g_ec600n_dev.reconnect_step = 0;
                transition_to_state(EC600N_STATE_MQTT_SUBSCRIBE);
            } else {
                ec600n_log("[EC600N] MQTT login failed, cleaning socket...\r\n");
                close_mqtt_socket_clean();
                transition_to_state(EC600N_STATE_DISCONNECTED);
            }
            break;

        /* Bước 14: Subscribe các topic cần nhận (Section 10) */
        case EC600N_STATE_MQTT_SUBSCRIBE:
            resubscribe_all_topics();
            transition_to_state(EC600N_STATE_MQTT_PUBLISH_TEST);
            break;

        /* Bước 15 & 16: Publish 'online' status (retain=true, QoS 1) & chuyển sang READY */
        case EC600N_STATE_MQTT_PUBLISH_TEST: {
            const char *online_payload = "online";
            uint16_t online_len = (uint16_t)strlen(online_payload);
            ec600n_log("[EC600N] Publishing status 'online' to '%s' (QoS 1, retain 1)...\r\n",
                       EC600N_TOPIC_STATUS);
            EC600N_PublishEx(EC600N_TOPIC_STATUS, (const uint8_t *)online_payload, online_len, 1, 1);
            s_need_reset_alert = false;
            s_pdp_fail_count = 0;
            s_reconnect_fail_cycles = 0;
            s_error_cycles = 0;
            s_ready_csq_fails = 0;
            transition_to_state(EC600N_STATE_READY);
            ec600n_log("==============================================\r\n");
            ec600n_log("   EC600N MQTT SYSTEM IS READY FOR TRAFFIC   \r\n");
            ec600n_log("==============================================\r\n");
            break;
        }

        /* Normal Operation Loop */
        case EC600N_STATE_READY:
            /* Periodic Signal Check every 30 seconds (only if modem is idle) */
            if (HAL_GetTick() - s_last_csq_tick >= 30000) {
                if (!g_ec600n_mqtt.pub_pending && !g_ec600n_parser.waiting_response) {
                    s_last_csq_tick = HAL_GetTick();
                    if (query_signal_quality()) {
                        s_ready_csq_fails = 0;
                    } else if (++s_ready_csq_fails >= 3U) {
                        s_ready_csq_fails = 0;
                        ec600n_log("[EC600N] Modem unresponsive in READY -> reconnecting...\r\n");
                        transition_to_state(EC600N_STATE_DISCONNECTED);
                    }
                }
            }
            break;

        /* Reconnect Flow with Progressive Backoff (2s, 5s, 10s, 30s -> auto soft-reset after 6 cycles) */
        case EC600N_STATE_DISCONNECTED: {
            s_reconnect_fail_cycles++;
            if (g_ec600n_dev.reconnect_step >= EC600N_RECONNECT_STEPS) {
                if (!s_need_reset_alert) {
                    s_need_reset_alert = true;
                    ec600n_log("[EC600N] 30s retry failed -> setting PING_ESP32 HIGH (need EC600N reset)\r\n");
                }
            }
            if (s_reconnect_fail_cycles >= 6U &&
                (s_last_auto_soft_reset_tick == 0U || (HAL_GetTick() - s_last_auto_soft_reset_tick >= 120000UL))) {
                s_last_auto_soft_reset_tick = HAL_GetTick();
                ec600n_log("[EC600N] Persistent reconnect failure (%u cycles) -> auto AT+CFUN=1,1\r\n",
                           (unsigned int)s_reconnect_fail_cycles);
                (void)EC600N_SoftReset();
                break;
            }
            uint8_t idx = (g_ec600n_dev.reconnect_step < EC600N_RECONNECT_STEPS)
                          ? g_ec600n_dev.reconnect_step
                          : (EC600N_RECONNECT_STEPS - 1);
            uint32_t delay = c_ec600n_reconnect_delays[idx];
            ec600n_log("[EC600N RECONNECT] Scheduled in %lu ms (Step %u/%d)...\r\n",
                       delay, idx + 1, EC600N_RECONNECT_STEPS);

            if (g_ec600n_dev.reconnect_step < EC600N_RECONNECT_STEPS) {
                g_ec600n_dev.reconnect_step++;
            }
            transition_to_state(EC600N_STATE_RECONNECT_WAIT);
            break;
        }

        case EC600N_STATE_RECONNECT_WAIT: {
            uint8_t step = (g_ec600n_dev.reconnect_step > 0) ? (g_ec600n_dev.reconnect_step - 1) : 0;
            if (step >= EC600N_RECONNECT_STEPS) step = EC600N_RECONNECT_STEPS - 1;
            uint32_t delay = c_ec600n_reconnect_delays[step];
            if (HAL_GetTick() - s_state_timer >= delay) {
                /* Check LTE Network registration first */
                if (!query_network_registration()) {
                    ec600n_log("[EC600N RECONNECT] Network lost, waiting for re-registration...\r\n");
                    transition_to_state(EC600N_STATE_WAIT_NETWORK);
                    break;
                }

                /* Check if PDP context is still active */
                if (!query_pdp_ip()) {
                    ec600n_log("[EC600N RECONNECT] PDP lost, reactivating PDP...\r\n");
                    transition_to_state(EC600N_STATE_ACTIVATE_PDP);
                    break;
                }

                /* PDP is active: refresh TLS, LWT & MQTT socket cleanly before opening */
                ec600n_log("[EC600N RECONNECT] PDP active (%s), reconfiguring TLS/MQTT...\r\n",
                           g_ec600n_dev.net_info.ip_address);
                transition_to_state(EC600N_STATE_CONFIG_TLS);
            }
            break;
        }

        case EC600N_STATE_ERROR:
            s_need_reset_alert = true;
            if (HAL_GetTick() - s_state_timer >= 10000U) {
                s_error_cycles++;
                if (s_error_cycles >= 2U &&
                    (s_last_auto_soft_reset_tick == 0U || (HAL_GetTick() - s_last_auto_soft_reset_tick >= 120000UL))) {
                    s_last_auto_soft_reset_tick = HAL_GetTick();
                    ec600n_log("[EC600N] Repeated ERROR state -> auto AT+CFUN=1,1\r\n");
                    (void)EC600N_SoftReset();
                } else {
                    s_at_retry_count = 0;
                    (void)ec600n_uart_recover();
                    send_modem_escape_sequence(true);
                    transition_to_state(EC600N_STATE_AT_CHECK);
                }
            }
            break;
    }
}

bool EC600N_IsReady(void)
{
    return (g_ec600n_dev.state == EC600N_STATE_READY);
}

bool EC600N_IsMQTTConnected(void)
{
    return ec600n_mqtt_is_connected();
}

bool EC600N_PublishEx(const char *topic, const uint8_t *payload, uint16_t length, uint8_t qos, uint8_t retain)
{
    if (topic == NULL || payload == NULL) return false;

    if (length == 0) {
        length = (uint16_t)strlen((const char *)payload);
    }

    ec600n_err_t err = ec600n_mqtt_client_pub(EC600N_MQTT_CLIENT_IDX,
                                              topic,
                                              payload,
                                              length,
                                              qos,
                                              retain,
                                              EC600N_MQTT_PUB_TIMEOUT_MS);
    return (err == EC600N_OK);
}

bool EC600N_Publish(const char *topic, const uint8_t *payload, uint16_t length)
{
    /* Default to QoS 1, Retain 0 as recommended by README_FIRMWARE_MQTT.md */
    return EC600N_PublishEx(topic, payload, length, 1, 0);
}

bool EC600N_Subscribe(const char *topic, uint8_t qos)
{
    if (topic == NULL) return false;

    /* Add to internal subscription list for reconnect */
    bool exists = false;
    for (uint8_t i = 0; i < g_ec600n_dev.sub_count; i++) {
        if (strcmp(g_ec600n_dev.sub_topics[i].topic, topic) == 0) {
            g_ec600n_dev.sub_topics[i].qos = qos;
            g_ec600n_dev.sub_topics[i].active = true;
            exists = true;
            break;
        }
    }

    if (!exists && g_ec600n_dev.sub_count < EC600N_MAX_SUB_TOPICS) {
        strncpy(g_ec600n_dev.sub_topics[g_ec600n_dev.sub_count].topic, topic, sizeof(g_ec600n_dev.sub_topics[0].topic) - 1);
        g_ec600n_dev.sub_topics[g_ec600n_dev.sub_count].qos = qos;
        g_ec600n_dev.sub_topics[g_ec600n_dev.sub_count].active = true;
        g_ec600n_dev.sub_count++;
    }

    /* If already connected, perform subscribe immediately */
    if (EC600N_IsMQTTConnected()) {
        return (ec600n_mqtt_client_sub(EC600N_MQTT_CLIENT_IDX, topic, qos, EC600N_MQTT_SUB_TIMEOUT_MS) == EC600N_OK);
    }

    return true; /* Subscribed will be executed once MQTT connects */
}

void EC600N_Reconnect(void)
{
    transition_to_state(EC600N_STATE_DISCONNECTED);
}

bool EC600N_SoftReset(void)
{
    if (ec600n_uart_get_handle() == NULL) {
        ec600n_uart_init(&huart1);
        ec600n_parser_init();
    }

    /* Reset parser/MQTT/retry counters so AT+CFUN=1,1 starts a clean recovery */
    g_ec600n_parser.waiting_response = false;
    g_ec600n_mqtt.pub_pending        = false;
    g_ec600n_mqtt.sub_pending        = false;
    g_ec600n_mqtt.is_connected       = false;
    g_ec600n_mqtt.is_opened          = false;
    g_ec600n_dev.reconnect_step      = 0;
    s_at_retry_count                 = 0;
    s_pdp_fail_count                 = 0;
    s_reconnect_fail_cycles          = 0;
    s_error_cycles                   = 0;
    s_ready_csq_fails                = 0;
    s_need_reset_alert               = false;

    /* Recover USART1 & DMA cleanly before issuing escape + AT+CFUN=1,1 */
    (void)ec600n_uart_recover();

    /* Abort any stuck '>' data-entry mode first */
    send_modem_escape_sequence(false);

    ec600n_log("[EC600N] Sending AT+CFUN=1,1 to reset modem...\r\n");
    ec600n_err_t ret = ec600n_parser_send_cmd("AT+CFUN=1,1", "OK", NULL, 0, 2000);
    if (ret != EC600N_OK) {
        /* If stuck in transparent/data mode, try +++ guard-time escape then retry once */
        send_modem_escape_sequence(true);
        ret = ec600n_parser_send_cmd("AT+CFUN=1,1", "OK", NULL, 0, 2000);
    }
    if (ret == EC600N_OK) {
        ec600n_log("[EC600N] AT+CFUN=1,1 accepted -> modem rebooting\r\n");
    } else {
        ec600n_log("[EC600N] AT+CFUN=1,1 returned err=%d (continuing re-init)\r\n", (int)ret);
    }

    transition_to_state(EC600N_STATE_BOOT_WAIT);
    return (ret == EC600N_OK);
}

bool EC600N_NeedsResetAlert(void)
{
    return s_need_reset_alert;
}

void EC600N_ClearResetAlert(void)
{
    s_need_reset_alert = false;
}

void EC600N_SetMQTTRecvCallback(ec600n_mqtt_recv_cb_t cb)
{
    g_ec600n_dev.mqtt_recv_cb = cb;
    ec600n_mqtt_set_recv_cb(cb);
}

ec600n_state_t EC600N_GetState(void)
{
    return g_ec600n_dev.state;
}

const char* EC600N_GetIP(void)
{
    return g_ec600n_dev.net_info.ip_address;
}

int16_t EC600N_GetRssiDbm(void)
{
    return g_ec600n_dev.net_info.signal.rssi_dbm;
}

uint8_t EC600N_GetSignalBars(void)
{
    return g_ec600n_dev.net_info.signal.bars;
}

const ec600n_info_t* EC600N_GetDeviceInfo(void)
{
    return &g_ec600n_dev.info;
}

/* -------------------------------------------------------------------------- */
/* Compatibility Interfaces for Legacy Code                                   */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_init(ec600n_device_t *dev, UART_HandleTypeDef *huart)
{
    (void)dev;
    (void)huart;
    EC600N_Init();
    return EC600N_OK;
}

void ec600n_process(ec600n_device_t *dev)
{
    (void)dev;
    EC600N_Process();
}

ec600n_err_t ec600n_check_communication(ec600n_device_t *dev)
{
    (void)dev;
    for (int i = 0; i < 5; i++) {
        if (ec600n_parser_send_cmd("AT", "OK", NULL, 0, 500) == EC600N_OK) {
            return EC600N_OK;
        }
        HAL_Delay(200);
    }
    return EC600N_ERR_TIMEOUT;
}

ec600n_err_t ec600n_echo(ec600n_device_t *dev, bool enable)
{
    (void)dev;
    return ec600n_parser_send_cmd(enable ? "ATE1" : "ATE0", "OK", NULL, 0, 1000);
}

ec600n_err_t ec600n_get_device_info(ec600n_device_t *dev)
{
    (void)dev;
    query_device_info();
    return EC600N_OK;
}

ec600n_err_t ec600n_check_sim(ec600n_device_t *dev)
{
    (void)dev;
    char resp[64];
    if (ec600n_parser_send_cmd("AT+CPIN?", "OK", resp, sizeof(resp), 2000) == EC600N_OK) {
        if (strstr(resp, "+CPIN: READY")) {
            g_ec600n_dev.sim_status = EC600N_SIM_READY;
            return EC600N_OK;
        }
    }
    return EC600N_ERR_SIM;
}

ec600n_err_t ec600n_get_signal(ec600n_device_t *dev, ec600n_signal_t *signal)
{
    (void)dev;
    if (query_signal_quality()) {
        if (signal) *signal = g_ec600n_dev.net_info.signal;
        return EC600N_OK;
    }
    return EC600N_ERR_AT_ERROR;
}

ec600n_err_t ec600n_wait_network_registered(ec600n_device_t *dev, uint32_t timeout_ms)
{
    (void)dev;
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < timeout_ms) {
        if (query_network_registration()) {
            query_operator_name();
            query_signal_quality();
            return EC600N_OK;
        }
        HAL_Delay(1000);
    }
    return EC600N_ERR_TIMEOUT;
}

ec600n_err_t ec600n_activate_pdp(ec600n_device_t *dev, const char *apn, const char *user, const char *pwd)
{
    (void)dev;
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+QICSGP=1,1,\"%s\",\"%s\",\"%s\",0",
             (apn && strlen(apn) > 0) ? apn : EC600N_APN,
             user ? user : "",
             pwd ? pwd : "");
    ec600n_parser_send_cmd(cmd, "OK", NULL, 0, 3000);

    if (ec600n_parser_send_cmd("AT+QIACT=1", "OK", NULL, 0, EC600N_PDP_ACT_TIMEOUT_MS) == EC600N_OK) {
        query_pdp_ip();
        return EC600N_OK;
    }
    return EC600N_ERR_NET;
}

ec600n_err_t ec600n_get_ip(ec600n_device_t *dev, char *ip_buf, uint8_t max_len)
{
    (void)dev;
    if (ip_buf == NULL || max_len == 0) return EC600N_ERR_PARAM;
    if (query_pdp_ip()) {
        strncpy(ip_buf, g_ec600n_dev.net_info.ip_address, max_len - 1);
        ip_buf[max_len - 1] = '\0';
        return EC600N_OK;
    }
    return EC600N_ERR_NET;
}

ec600n_err_t ec600n_get_time(ec600n_device_t *dev, ec600n_time_t *time)
{
    (void)dev;
    if (time == NULL) return EC600N_ERR_PARAM;

    char resp[64];
    if (ec600n_parser_send_cmd("AT+CCLK?", "OK", resp, sizeof(resp), 1000) == EC600N_OK) {
        char *p = strchr(resp, '\"');
        if (p) {
            int y, m, d, hh, mm, ss, tz;
            char sign;
            if (sscanf(p + 1, "%d/%d/%d,%d:%d:%d%c%d", &y, &m, &d, &hh, &mm, &ss, &sign, &tz) >= 7) {
                time->year   = 2000 + y;
                time->month  = (uint8_t)m;
                time->day    = (uint8_t)d;
                time->hour   = (uint8_t)hh;
                time->minute = (uint8_t)mm;
                time->second = (uint8_t)ss;
                time->tz_quarters = (sign == '-') ? -tz : tz;
                return EC600N_OK;
            }
        }
    }
    return EC600N_ERR_AT_ERROR;
}

ec600n_err_t ec600n_sync_ntp(ec600n_device_t *dev, const char *server)
{
    (void)dev;
    char cmd[64];
    const char *srv = (server && server[0]) ? server : "pool.ntp.org";
    snprintf(cmd, sizeof(cmd), "AT+QNTP=%u,\"%s\",123,1", (unsigned int)EC600N_PDP_CONTEXT_ID, srv);
    ec600n_log("[EC600N NTP] Syncing clock via 4G NTP server '%s'...\r\n", srv);
    char resp[64];
    if (ec600n_parser_send_cmd(cmd, "OK", resp, sizeof(resp), 3000) == EC600N_OK) {
        return EC600N_OK;
    }
    return EC600N_ERR_AT_ERROR;
}

ec600n_err_t ec600n_ping(ec600n_device_t *dev, const char *host, uint32_t *rtt_ms)
{
    (void)dev;
    if (host == NULL) return EC600N_ERR_PARAM;

    char cmd[64];
    char resp[128];
    snprintf(cmd, sizeof(cmd), "AT+QPING=1,\"%s\",4,1", host);
    if (ec600n_parser_send_cmd(cmd, "OK", resp, sizeof(resp), 10000) == EC600N_OK) {
        char *p = strstr(resp, "+QPING: ");
        if (p) {
            int err = -1, bytes = 0, rtt = 0;
            char ip[32] = {0};
            if (sscanf(p + 8, "%d,\"%[^\"]\",%d,%d", &err, ip, &bytes, &rtt) >= 4 && err == 0) {
                if (rtt_ms) *rtt_ms = (uint32_t)rtt;
                return EC600N_OK;
            }
        }
    }
    return EC600N_ERR_NET;
}

ec600n_err_t ec600n_mqtt_connect(ec600n_device_t *dev, const ec600n_mqtt_cfg_t *cfg)
{
    (void)dev;
    if (cfg == NULL || cfg->broker == NULL) return EC600N_ERR_PARAM;

    ec600n_mqtt_cfg_tls(EC600N_SSL_CTX_ID, EC600N_SSL_VERSION, EC600N_SSL_SNI, EC600N_SSL_SECLEVEL);
    ec600n_mqtt_cfg_params(EC600N_MQTT_CLIENT_IDX, EC600N_SSL_CTX_ID, EC600N_MQTT_VERSION, EC600N_PDP_CONTEXT_ID, cfg->keepalive_sec);

    if (ec600n_mqtt_client_open(EC600N_MQTT_CLIENT_IDX, cfg->broker, cfg->port, EC600N_MQTT_OPEN_TIMEOUT_MS) != EC600N_OK) {
        return EC600N_ERR_MQTT;
    }

    return ec600n_mqtt_client_conn(EC600N_MQTT_CLIENT_IDX,
                                   cfg->client_id ? cfg->client_id : EC600N_MQTT_CLIENT_ID,
                                   cfg->username,
                                   cfg->password,
                                   EC600N_MQTT_CONN_TIMEOUT_MS);
}

ec600n_err_t ec600n_mqtt_publish(ec600n_device_t *dev, const char *topic, const char *payload, uint8_t qos, uint8_t retain)
{
    (void)dev;
    if (topic == NULL || payload == NULL) return EC600N_ERR_PARAM;
    return ec600n_mqtt_client_pub(EC600N_MQTT_CLIENT_IDX,
                                  topic,
                                  (const uint8_t *)payload,
                                  (uint16_t)strlen(payload),
                                  qos,
                                  retain,
                                  EC600N_MQTT_PUB_TIMEOUT_MS);
}

ec600n_err_t ec600n_mqtt_subscribe(ec600n_device_t *dev, const char *topic, uint8_t qos)
{
    (void)dev;
    return EC600N_Subscribe(topic, qos) ? EC600N_OK : EC600N_ERR_MQTT;
}

void ec600n_set_mqtt_recv_cb(ec600n_device_t *dev, ec600n_mqtt_recv_cb_t cb)
{
    (void)dev;
    EC600N_SetMQTTRecvCallback(cb);
}

static ec600n_sms_recv_cb_t s_sms_cb = NULL;
void ec600n_set_sms_recv_cb(ec600n_device_t *dev, ec600n_sms_recv_cb_t cb)
{
    (void)dev;
    s_sms_cb = cb;
}

ec600n_err_t ec600n_sms_read(ec600n_device_t *dev, uint8_t index, ec600n_sms_t *sms)
{
    (void)dev;
    if (sms == NULL) return EC600N_ERR_PARAM;

    char cmd[32];
    char resp[256];
    snprintf(cmd, sizeof(cmd), "AT+CMGR=%hhu", index);
    if (ec600n_parser_send_cmd(cmd, "OK", resp, sizeof(resp), 5000) == EC600N_OK) {
        char *p = strstr(resp, "+CMGR: ");
        if (p) {
            sms->index = index;
            char *line1 = strtok(p, "\r\n");
            (void)line1;
            char *body = strtok(NULL, "\r\n");
            if (body) {
                strncpy(sms->text, body, sizeof(sms->text) - 1);
                sms->text[sizeof(sms->text) - 1] = '\0';
                return EC600N_OK;
            }
        }
    }
    return EC600N_ERR_AT_ERROR;
}

ec600n_err_t ec600n_sms_delete(ec600n_device_t *dev, uint8_t index)
{
    (void)dev;
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CMGD=%hhu", index);
    return ec600n_parser_send_cmd(cmd, "OK", NULL, 0, 5000);
}

ec600n_err_t ec600n_http_get(ec600n_device_t *dev, const char *url, char *response, uint16_t max_len, uint32_t timeout_ms)
{
    (void)dev;
    if (url == NULL) return EC600N_ERR_PARAM;

    char cmd[64];
    ec600n_parser_send_cmd("AT+QHTTPCFG=\"contextid\",1", "OK", NULL, 0, 2000);
    ec600n_parser_send_cmd("AT+QHTTPCFG=\"responseheader\",0", "OK", NULL, 0, 2000);

    uint16_t url_len = (uint16_t)strlen(url);
    snprintf(cmd, sizeof(cmd), "AT+QHTTPURL=%hu,60", url_len);
    if (ec600n_parser_send_cmd(cmd, "CONNECT", NULL, 0, 5000) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }

    if (ec600n_parser_send_raw((const uint8_t *)url, url_len, 5000) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }

    if (ec600n_parser_send_cmd("AT+QHTTPGET=60", "OK", NULL, 0, timeout_ms) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }

    if (response && max_len > 0) {
        return ec600n_parser_send_cmd("AT+QHTTPREAD=60", "OK", response, max_len, timeout_ms);
    }
    return EC600N_OK;
}

ec600n_err_t ec600n_http_post(ec600n_device_t *dev, const char *url, const char *content_type, const char *body, char *response, uint16_t max_len, uint32_t timeout_ms)
{
    (void)dev;
    (void)content_type;
    if (url == NULL || body == NULL) return EC600N_ERR_PARAM;

    char cmd[64];
    ec600n_parser_send_cmd("AT+QHTTPCFG=\"contextid\",1", "OK", NULL, 0, 2000);

    uint16_t url_len = (uint16_t)strlen(url);
    snprintf(cmd, sizeof(cmd), "AT+QHTTPURL=%hu,60", url_len);
    if (ec600n_parser_send_cmd(cmd, "CONNECT", NULL, 0, 5000) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }
    if (ec600n_parser_send_raw((const uint8_t *)url, url_len, 5000) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }

    uint16_t body_len = (uint16_t)strlen(body);
    snprintf(cmd, sizeof(cmd), "AT+QHTTPPOST=%hu,60,60", body_len);
    if (ec600n_parser_send_cmd(cmd, "CONNECT", NULL, 0, 5000) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }
    if (ec600n_parser_send_raw((const uint8_t *)body, body_len, 5000) != EC600N_OK) {
        return EC600N_ERR_HTTP;
    }

    if (response && max_len > 0) {
        return ec600n_parser_send_cmd("AT+QHTTPREAD=60", "OK", response, max_len, timeout_ms);
    }
    return EC600N_OK;
}
