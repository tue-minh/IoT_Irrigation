/**
  ******************************************************************************
  * @file    ec600n_uart.h
  * @brief   Low-level UART communication with 2-way DMA, IDLE line detection,
  *          and circular ring buffer for Quectel EC600N.
  ******************************************************************************
  */

#ifndef __EC600N_UART_H__
#define __EC600N_UART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "ec600n_config.h"
#include <stdbool.h>
#include <stdint.h>

/* Result / Error codes */
typedef enum {
    EC600N_OK                 =  0,
    EC600N_ERR_TIMEOUT        = -1,
    EC600N_ERR_AT_ERROR       = -2,
    EC600N_ERR_PARAM          = -3,
    EC600N_ERR_BUSY           = -4,
    EC600N_ERR_BUFFER_FULL    = -5,
    EC600N_ERR_NOT_READY      = -6,
    EC600N_ERR_SIM            = -7,
    EC600N_ERR_NET            = -8,
    EC600N_ERR_SOCKET         = -9,
    EC600N_ERR_MQTT           = -10,
    EC600N_ERR_HTTP           = -11
} ec600n_err_t;

/* Software circular FIFO buffer */
typedef struct {
    uint8_t           buf[EC600N_RING_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} ec600n_ring_buf_t;

/* UART Transport context */
typedef struct {
    UART_HandleTypeDef  *huart;
    uint8_t              dma_rx_buf[EC600N_DMA_RX_BUFFER_SIZE];
    uint8_t              dma_tx_buf[EC600N_DMA_TX_BUFFER_SIZE];
    volatile uint16_t    dma_rx_last_pos;
    ec600n_ring_buf_t    rx_ring;
    volatile bool        tx_complete;
    volatile bool        is_initialized;
} ec600n_uart_ctx_t;

extern ec600n_uart_ctx_t g_ec600n_uart_ctx;

/* Lifecycle and operations */
ec600n_err_t ec600n_uart_init(UART_HandleTypeDef *huart);
ec600n_err_t ec600n_uart_recover(void);
ec600n_err_t ec600n_uart_send(const uint8_t *data, uint16_t len, uint32_t timeout_ms);
bool         ec600n_uart_pop(uint8_t *byte);
bool         ec600n_uart_push(uint8_t byte);
uint16_t     ec600n_uart_available(void);
void         ec600n_uart_flush(void);
UART_HandleTypeDef* ec600n_uart_get_handle(void);

/* HAL Callbacks routed from ISR */
void ec600n_uart_rx_event_cb(UART_HandleTypeDef *huart, uint16_t size);
void ec600n_uart_tx_cplt_cb(UART_HandleTypeDef *huart);
void ec600n_uart_error_cb(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* __EC600N_UART_H__ */
