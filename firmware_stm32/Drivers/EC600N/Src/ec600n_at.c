/**
  ******************************************************************************
  * @file    ec600n_at.c
  * @brief   Legacy compatibility wrappers routing to ec600n_uart and ec600n_parser.
  ******************************************************************************
  */

#include "ec600n_at.h"
#include <string.h>

ec600n_at_t *g_ec600n_at_handle = NULL;
static ec600n_at_t s_default_legacy_at;

ec600n_err_t ec600n_at_init(ec600n_at_t *at, UART_HandleTypeDef *huart)
{
    if (at == NULL) {
        at = &s_default_legacy_at;
    }
    g_ec600n_at_handle = at;
    at->huart = huart;

    ec600n_err_t ret = ec600n_uart_init(huart);
    if (ret != EC600N_OK) return ret;

    return ec600n_parser_init();
}

void ec600n_at_process(ec600n_at_t *at)
{
    (void)at;
    ec600n_parser_process();
}

ec600n_err_t ec600n_at_send_cmd(ec600n_at_t *at,
                                const char *cmd,
                                const char *expected_resp,
                                char *resp_out,
                                uint16_t resp_max_len,
                                uint32_t timeout_ms)
{
    (void)at;
    return ec600n_parser_send_cmd(cmd, expected_resp, resp_out, resp_max_len, timeout_ms);
}

ec600n_err_t ec600n_at_send_raw(ec600n_at_t *at,
                                const uint8_t *data,
                                uint16_t len,
                                uint32_t timeout_ms)
{
    (void)at;
    return ec600n_parser_send_raw(data, len, timeout_ms);
}

ec600n_err_t ec600n_at_register_urc(ec600n_at_t *at,
                                    const char *prefix,
                                    ec600n_urc_cb_t callback,
                                    void *user_data)
{
    (void)at;
    return ec600n_parser_register_urc(prefix, (ec600n_urc_fn_t)callback, user_data);
}

ec600n_err_t ec600n_at_unregister_urc(ec600n_at_t *at, const char *prefix)
{
    (void)at;
    return ec600n_parser_unregister_urc(prefix);
}

void ec600n_at_rx_event_callback(ec600n_at_t *at, uint16_t size)
{
    (void)at;
    (void)size;
}

void ec600n_at_tx_cplt_callback(ec600n_at_t *at)
{
    (void)at;
}

void ec600n_at_error_callback(ec600n_at_t *at)
{
    (void)at;
}
