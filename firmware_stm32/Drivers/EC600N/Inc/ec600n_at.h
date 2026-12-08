/**
  ******************************************************************************
  * @file    ec600n_at.h
  * @brief   Backward compatibility interface for legacy EC600N AT engine.
  ******************************************************************************
  */

#ifndef __EC600N_AT_H__
#define __EC600N_AT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ec600n_config.h"
#include "ec600n_uart.h"
#include "ec600n_parser.h"
#include <stdbool.h>
#include <stdint.h>

typedef void (*ec600n_urc_cb_t)(const char *line, void *user_data);

typedef struct {
    uint8_t             buffer[EC600N_RING_BUFFER_SIZE];
    volatile uint16_t   head;
    volatile uint16_t   tail;
} ec600n_ring_buffer_t;

typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t             dma_rx_buf[EC600N_DMA_RX_BUFFER_SIZE];
    uint8_t             dma_tx_buf[EC600N_DMA_TX_BUFFER_SIZE];
    uint16_t            dma_rx_last_pos;
    ec600n_ring_buffer_t ring_buf;
    volatile bool       tx_complete;
    volatile bool       waiting_response;
    const char         *expected_resp;
    char               *cmd_resp_buf;
    uint16_t            cmd_resp_max_len;
    uint16_t            cmd_resp_len;
    volatile ec600n_err_t cmd_status;
    char                line_buf[EC600N_LINE_BUFFER_SIZE];
    uint16_t            line_len;
    ec600n_urc_reg_t    urc_table[EC600N_MAX_URC_HANDLERS];
    uint8_t             urc_count;
} ec600n_at_t;

extern ec600n_at_t *g_ec600n_at_handle;

/* Legacy API Wrappers */
ec600n_err_t ec600n_at_init(ec600n_at_t *at, UART_HandleTypeDef *huart);
void         ec600n_at_process(ec600n_at_t *at);
ec600n_err_t ec600n_at_send_cmd(ec600n_at_t *at,
                                const char *cmd,
                                const char *expected_resp,
                                char *resp_out,
                                uint16_t resp_max_len,
                                uint32_t timeout_ms);

ec600n_err_t ec600n_at_send_raw(ec600n_at_t *at,
                                const uint8_t *data,
                                uint16_t len,
                                uint32_t timeout_ms);

ec600n_err_t ec600n_at_register_urc(ec600n_at_t *at,
                                    const char *prefix,
                                    ec600n_urc_cb_t callback,
                                    void *user_data);

ec600n_err_t ec600n_at_unregister_urc(ec600n_at_t *at, const char *prefix);

void ec600n_at_rx_event_callback(ec600n_at_t *at, uint16_t size);
void ec600n_at_tx_cplt_callback(ec600n_at_t *at);
void ec600n_at_error_callback(ec600n_at_t *at);

#ifdef __cplusplus
}
#endif

#endif /* __EC600N_AT_H__ */
