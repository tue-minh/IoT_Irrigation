/**
  ******************************************************************************
  * @file    ec600n_parser.h
  * @brief   AT command response parser and URC dispatcher for Quectel EC600N.
  ******************************************************************************
  */

#ifndef __EC600N_PARSER_H__
#define __EC600N_PARSER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ec600n_uart.h"
#include <stdbool.h>
#include <stdint.h>

/* URC Callback signature */
typedef void (*ec600n_urc_fn_t)(const char *line, void *user_data);

/* URC registration entry */
typedef struct {
    const char          *prefix;
    ec600n_urc_fn_t      callback;
    void                *user_data;
} ec600n_urc_reg_t;

/* Parser Context */
typedef struct {
    /* Synchronous command execution state */
    volatile bool       waiting_response;
    const char         *expected_resp;
    char               *cmd_resp_buf;
    uint16_t            cmd_resp_max_len;
    uint16_t            cmd_resp_len;
    volatile ec600n_err_t cmd_status;

    /* Line assembly buffer */
    char                line_buf[EC600N_LINE_BUFFER_SIZE];
    uint16_t            line_len;

    /* Registered URC handlers */
    ec600n_urc_reg_t    urc_table[EC600N_MAX_URC_HANDLERS];
    uint8_t             urc_count;
} ec600n_parser_ctx_t;

extern ec600n_parser_ctx_t g_ec600n_parser;

/* Parser Operations */
ec600n_err_t ec600n_parser_init(void);
void         ec600n_parser_process(void);

/* Synchronous AT Command Interface */
ec600n_err_t ec600n_parser_send_cmd(const char *cmd,
                                    const char *expected_resp,
                                    char *resp_out,
                                    uint16_t max_len,
                                    uint32_t timeout_ms);

ec600n_err_t ec600n_parser_send_raw(const uint8_t *data,
                                    uint16_t len,
                                    uint32_t timeout_ms);

/* URC Registration */
ec600n_err_t ec600n_parser_register_urc(const char *prefix,
                                        ec600n_urc_fn_t callback,
                                        void *user_data);

ec600n_err_t ec600n_parser_unregister_urc(const char *prefix);

/* Unified Debug Logging */
void ec600n_log(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* __EC600N_PARSER_H__ */
