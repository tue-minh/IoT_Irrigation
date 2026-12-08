/**
  ******************************************************************************
  * @file    ec600n_parser.c
  * @brief   Implementation of AT response parser, URC dispatcher and logging.
  ******************************************************************************
  */

#include "ec600n_parser.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

#if (EC600N_DEBUG_USE_USB_CDC == 1)
#include "usbd_cdc_if.h"
#include "usb_device.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
static uint8_t s_usb_tx_buf[768];
#endif

ec600n_parser_ctx_t g_ec600n_parser;

/* -------------------------------------------------------------------------- */
/* Logging Function                                                           */
/* -------------------------------------------------------------------------- */
void ec600n_log(const char *fmt, ...)
{
#if (EC600N_DEBUG_ENABLE == 1)
    static bool s_in_log = false;
    static char s_log_buf[768];
    if (s_in_log) return;
    s_in_log = true;

    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(s_log_buf, sizeof(s_log_buf), fmt, args);
    va_end(args);

    if (len <= 0) {
        s_in_log = false;
        return;
    }
    if (len >= (int)sizeof(s_log_buf)) {
        len = (int)sizeof(s_log_buf) - 1;
    }

#if (EC600N_DEBUG_USE_USB_CDC == 1)
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
    {
        uint32_t start = HAL_GetTick();
        USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
        while (hcdc != NULL && hcdc->TxState != 0)
        {
            if (HAL_GetTick() - start > 20) {
                s_in_log = false;
                return; /* Drop packet instead of corrupting ongoing USB transfer */
            }
        }
        memcpy(s_usb_tx_buf, s_log_buf, (size_t)len);
        CDC_Transmit_FS(s_usb_tx_buf, (uint16_t)len);
    }
#else
    printf("%s", s_log_buf);
#endif
    s_in_log = false;
#endif
}

/* -------------------------------------------------------------------------- */
/* Parser Initialization                                                      */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_parser_init(void)
{
    memset(&g_ec600n_parser, 0, sizeof(ec600n_parser_ctx_t));
    return EC600N_OK;
}

/* -------------------------------------------------------------------------- */
/* URC Registration                                                           */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_parser_register_urc(const char *prefix,
                                        ec600n_urc_fn_t callback,
                                        void *user_data)
{
    if (prefix == NULL || callback == NULL) {
        return EC600N_ERR_PARAM;
    }

    if (g_ec600n_parser.urc_count >= EC600N_MAX_URC_HANDLERS) {
        return EC600N_ERR_BUFFER_FULL;
    }

    /* Check if already registered */
    for (uint8_t i = 0; i < g_ec600n_parser.urc_count; i++) {
        if (strcmp(g_ec600n_parser.urc_table[i].prefix, prefix) == 0) {
            g_ec600n_parser.urc_table[i].callback = callback;
            g_ec600n_parser.urc_table[i].user_data = user_data;
            return EC600N_OK;
        }
    }

    g_ec600n_parser.urc_table[g_ec600n_parser.urc_count].prefix = prefix;
    g_ec600n_parser.urc_table[g_ec600n_parser.urc_count].callback = callback;
    g_ec600n_parser.urc_table[g_ec600n_parser.urc_count].user_data = user_data;
    g_ec600n_parser.urc_count++;

    return EC600N_OK;
}

ec600n_err_t ec600n_parser_unregister_urc(const char *prefix)
{
    if (prefix == NULL) return EC600N_ERR_PARAM;

    for (uint8_t i = 0; i < g_ec600n_parser.urc_count; i++) {
        if (strcmp(g_ec600n_parser.urc_table[i].prefix, prefix) == 0) {
            for (uint8_t j = i; j < g_ec600n_parser.urc_count - 1; j++) {
                g_ec600n_parser.urc_table[j] = g_ec600n_parser.urc_table[j + 1];
            }
            g_ec600n_parser.urc_count--;
            return EC600N_OK;
        }
    }
    return EC600N_ERR_PARAM;
}

/* -------------------------------------------------------------------------- */
/* Internal Line & URC Handling                                               */
/* -------------------------------------------------------------------------- */
static void handle_parsed_line(const char *line)
{
    if (line == NULL || line[0] == '\0') {
        return;
    }

#if (EC600N_DEBUG_DUMP_AT == 1)
    ec600n_log("[EC600N RX] %s\r\n", line);
#endif

    /* 1. Check against registered URC handlers */
    bool matched_urc = false;
    for (uint8_t i = 0; i < g_ec600n_parser.urc_count; i++) {
        size_t prefix_len = strlen(g_ec600n_parser.urc_table[i].prefix);
        if (strncmp(line, g_ec600n_parser.urc_table[i].prefix, prefix_len) == 0) {
            matched_urc = true;
            if (g_ec600n_parser.urc_table[i].callback) {
                g_ec600n_parser.urc_table[i].callback(line, g_ec600n_parser.urc_table[i].user_data);
            }
            break;
        }
    }

    /* If it was a URC, do not treat as AT command response unless explicitly expecting it */
    if (matched_urc) {
        if (!g_ec600n_parser.waiting_response ||
            g_ec600n_parser.expected_resp == NULL ||
            strstr(line, g_ec600n_parser.expected_resp) == NULL) {
            return;
        }
    }

    /* 2. Process command response if in waiting state */
    if (g_ec600n_parser.waiting_response) {
        /* Append line to output buffer if provided */
        if (g_ec600n_parser.cmd_resp_buf && g_ec600n_parser.cmd_resp_max_len > 0) {
            uint16_t cur_len = g_ec600n_parser.cmd_resp_len;
            int appended = snprintf(g_ec600n_parser.cmd_resp_buf + cur_len,
                                    g_ec600n_parser.cmd_resp_max_len - cur_len,
                                    "%s\r\n", line);
            if (appended > 0) {
                g_ec600n_parser.cmd_resp_len += (uint16_t)appended;
            }
        }

        /* Check for expected response */
        if (g_ec600n_parser.expected_resp != NULL && strstr(line, g_ec600n_parser.expected_resp) != NULL) {
            g_ec600n_parser.cmd_status = EC600N_OK;
            g_ec600n_parser.waiting_response = false;
            return;
        }

        /* Check for error responses */
        if (strcmp(line, "ERROR") == 0 ||
            strncmp(line, "+CME ERROR:", 11) == 0 ||
            strncmp(line, "+CMS ERROR:", 11) == 0) {
            g_ec600n_parser.cmd_status = EC600N_ERR_AT_ERROR;
            g_ec600n_parser.waiting_response = false;
            return;
        }
    }
}

__attribute__((weak)) void ec600n_watchdog_kick(void)
{
}

void ec600n_parser_process(void)
{
    static bool s_parsing = false;
    if (s_parsing) return;
    s_parsing = true;

    ec600n_watchdog_kick();

    uint8_t b;
    static bool s_in_qmtrecv = false;

    while (ec600n_uart_pop(&b)) {
        /* Prompt '>' detection for data entry commands (only at start of line, not inside +QMTRECV) */
        if (b == '>' && !s_in_qmtrecv && g_ec600n_parser.line_len == 0 &&
            g_ec600n_parser.waiting_response &&
            g_ec600n_parser.expected_resp &&
            strcmp(g_ec600n_parser.expected_resp, ">") == 0) {
            g_ec600n_parser.cmd_status = EC600N_OK;
            g_ec600n_parser.waiting_response = false;
            continue;
        }

        if (b == '\r') {
            continue; /* Ignore carriage return */
        }

        if (b == '\n') {
            if (g_ec600n_parser.line_len > 0) {
                g_ec600n_parser.line_buf[g_ec600n_parser.line_len] = '\0';

                /* Check if this is the start of an MQTT receive URC */
                if (strncmp(g_ec600n_parser.line_buf, "+QMTRECV:", 9) == 0) {
                    /* Check if the line already closed JSON '}' */
                    const char *has_brace_open = strchr(g_ec600n_parser.line_buf, '{');
                    const char *has_brace_close = strrchr(g_ec600n_parser.line_buf, '}');

                    if (has_brace_open && !has_brace_close) {
                        /* JSON is split across multiple lines -> keep buffer, continue accumulating */
                        s_in_qmtrecv = true;
                    } else {
                        handle_parsed_line(g_ec600n_parser.line_buf);
                        g_ec600n_parser.line_len = 0;
                        s_in_qmtrecv = false;
                    }
                } else if (s_in_qmtrecv) {
                    /* In progress of multiline JSON accumulation */
                    const char *has_brace_close = strrchr(g_ec600n_parser.line_buf, '}');
                    if (has_brace_close) {
                        handle_parsed_line(g_ec600n_parser.line_buf);
                        g_ec600n_parser.line_len = 0;
                        s_in_qmtrecv = false;
                    }
                } else {
                    handle_parsed_line(g_ec600n_parser.line_buf);
                    g_ec600n_parser.line_len = 0;
                }
            }
        } else {
            if (g_ec600n_parser.line_len < EC600N_LINE_BUFFER_SIZE - 1) {
                g_ec600n_parser.line_buf[g_ec600n_parser.line_len++] = (char)b;
            } else {
                /* Buffer overflow protection */
                g_ec600n_parser.line_buf[g_ec600n_parser.line_len] = '\0';
                handle_parsed_line(g_ec600n_parser.line_buf);
                g_ec600n_parser.line_len = 0;
                s_in_qmtrecv = false;
            }
        }
    }

    s_parsing = false;
}

/* -------------------------------------------------------------------------- */
/* Synchronous Command Execution                                              */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_parser_send_cmd(const char *cmd,
                                    const char *expected_resp,
                                    char *resp_out,
                                    uint16_t max_len,
                                    uint32_t timeout_ms)
{
    if (cmd == NULL) return EC600N_ERR_PARAM;

    if (g_ec600n_parser.waiting_response) {
        ec600n_log("[EC600N ERR] Parser busy, cannot send '%s'\r\n", cmd);
        return EC600N_ERR_BUSY;
    }

    g_ec600n_parser.expected_resp    = expected_resp;
    g_ec600n_parser.cmd_resp_buf     = resp_out;
    g_ec600n_parser.cmd_resp_max_len = max_len;
    g_ec600n_parser.cmd_resp_len     = 0;
    g_ec600n_parser.cmd_status       = EC600N_ERR_TIMEOUT;
    g_ec600n_parser.waiting_response = true;

    if (resp_out && max_len > 0) {
        resp_out[0] = '\0';
    }

#if (EC600N_DEBUG_DUMP_AT == 1)
    ec600n_log("[EC600N TX] %s\r\n", cmd);
#endif

    static char s_full_cmd[512];
    int len = snprintf(s_full_cmd, sizeof(s_full_cmd), "%s\r\n", cmd);
    if (len <= 0 || (uint16_t)len >= sizeof(s_full_cmd)) {
        g_ec600n_parser.waiting_response = false;
        return EC600N_ERR_PARAM;
    }

    ec600n_err_t ret = ec600n_uart_send((const uint8_t *)s_full_cmd, (uint16_t)len, timeout_ms);
    if (ret != EC600N_OK) {
        g_ec600n_parser.waiting_response = false;
        return ret;
    }

    /* Wait for response while driving parser process */
    uint32_t start = HAL_GetTick();
    while (g_ec600n_parser.waiting_response) {
        ec600n_parser_process();

        if (HAL_GetTick() - start >= timeout_ms) {
            g_ec600n_parser.waiting_response = false;
            ec600n_log("[EC600N] Command '%s' timeout (%lu ms)\r\n", cmd, timeout_ms);
            return EC600N_ERR_TIMEOUT;
        }
    }

    return g_ec600n_parser.cmd_status;
}

ec600n_err_t ec600n_parser_send_raw(const uint8_t *data,
                                    uint16_t len,
                                    uint32_t timeout_ms)
{
    return ec600n_uart_send(data, len, timeout_ms);
}

/* -------------------------------------------------------------------------- */
/* Weak HAL Callbacks Routing                                                 */
/* -------------------------------------------------------------------------- */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    ec600n_uart_rx_event_cb(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    ec600n_uart_tx_cplt_cb(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    ec600n_uart_error_cb(huart);
}
