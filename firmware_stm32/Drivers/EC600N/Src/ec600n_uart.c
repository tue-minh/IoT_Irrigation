/**
  ******************************************************************************
  * @file    ec600n_uart.c
  * @brief   Implementation of low-level UART 2-way DMA with circular ring buffer.
  ******************************************************************************
  */

#include "ec600n_uart.h"
#include "usart.h"
#include <string.h>

ec600n_uart_ctx_t g_ec600n_uart_ctx;

/* -------------------------------------------------------------------------- */
/* Ring Buffer Operations                                                     */
/* -------------------------------------------------------------------------- */
bool ec600n_uart_push(uint8_t byte)
{
    ec600n_ring_buf_t *rb = &g_ec600n_uart_ctx.rx_ring;
    uint16_t next = (rb->head + 1) % EC600N_RING_BUFFER_SIZE;
    if (next == rb->tail) {
        /* Buffer overflow - drop oldest byte to maintain latest data */
        rb->tail = (rb->tail + 1) % EC600N_RING_BUFFER_SIZE;
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

bool ec600n_uart_pop(uint8_t *byte)
{
    if (byte == NULL) return false;
    ec600n_ring_buf_t *rb = &g_ec600n_uart_ctx.rx_ring;
    if (rb->head == rb->tail) {
        return false; /* Empty */
    }
    *byte = rb->buf[rb->tail];
    rb->tail = (rb->tail + 1) % EC600N_RING_BUFFER_SIZE;
    return true;
}

uint16_t ec600n_uart_available(void)
{
    ec600n_ring_buf_t *rb = &g_ec600n_uart_ctx.rx_ring;
    if (rb->head >= rb->tail) {
        return (rb->head - rb->tail);
    }
    return (EC600N_RING_BUFFER_SIZE - rb->tail + rb->head);
}

void ec600n_uart_flush(void)
{
    g_ec600n_uart_ctx.rx_ring.head = 0;
    g_ec600n_uart_ctx.rx_ring.tail = 0;
}

UART_HandleTypeDef* ec600n_uart_get_handle(void)
{
    return g_ec600n_uart_ctx.huart;
}

/* -------------------------------------------------------------------------- */
/* Hardware Initialization                                                    */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_uart_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return EC600N_ERR_PARAM;
    }

    memset(&g_ec600n_uart_ctx, 0, sizeof(ec600n_uart_ctx_t));
    g_ec600n_uart_ctx.huart = huart;
    g_ec600n_uart_ctx.tx_complete = true;

    /* Reconfigure RX DMA channel to CIRCULAR mode if configured as NORMAL */
    if (huart->hdmarx != NULL && huart->hdmarx->Init.Mode != DMA_CIRCULAR) {
        huart->hdmarx->Init.Mode = DMA_CIRCULAR;
        HAL_DMA_Init(huart->hdmarx);
    }

    /* Start DMA Reception with IDLE Line detection */
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(huart,
                                                            g_ec600n_uart_ctx.dma_rx_buf,
                                                            EC600N_DMA_RX_BUFFER_SIZE);
    if (status != HAL_OK) {
        return EC600N_ERR_NOT_READY;
    }

    g_ec600n_uart_ctx.is_initialized = true;
    return EC600N_OK;
}

ec600n_err_t ec600n_uart_recover(void)
{
    UART_HandleTypeDef *huart = g_ec600n_uart_ctx.huart ? g_ec600n_uart_ctx.huart : &huart1;
    (void)HAL_UART_Abort(huart);
    (void)HAL_UART_DeInit(huart);
    MX_USART1_UART_Init();
    return ec600n_uart_init(huart);
}

/* -------------------------------------------------------------------------- */
/* Transmission via DMA                                                       */
/* -------------------------------------------------------------------------- */
ec600n_err_t ec600n_uart_send(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (data == NULL || len == 0 || g_ec600n_uart_ctx.huart == NULL) {
        return EC600N_ERR_PARAM;
    }

    if (len > EC600N_DMA_TX_BUFFER_SIZE) {
        return EC600N_ERR_BUFFER_FULL;
    }

    /* Wait for previous DMA TX to finish */
    uint32_t start = HAL_GetTick();
    while (!g_ec600n_uart_ctx.tx_complete) {
        if (HAL_GetTick() - start >= timeout_ms) {
            HAL_UART_AbortTransmit(g_ec600n_uart_ctx.huart);
            g_ec600n_uart_ctx.tx_complete = true;
            break;
        }
    }

    memcpy(g_ec600n_uart_ctx.dma_tx_buf, data, len);
    g_ec600n_uart_ctx.tx_complete = false;

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(g_ec600n_uart_ctx.huart,
                                                     g_ec600n_uart_ctx.dma_tx_buf,
                                                     len);
    if (status != HAL_OK) {
        HAL_UART_AbortTransmit(g_ec600n_uart_ctx.huart);
        g_ec600n_uart_ctx.tx_complete = true;
        return EC600N_ERR_BUSY;
    }

    /* Wait for TX completion */
    start = HAL_GetTick();
    while (!g_ec600n_uart_ctx.tx_complete) {
        if (HAL_GetTick() - start >= timeout_ms) {
            HAL_UART_AbortTransmit(g_ec600n_uart_ctx.huart);
            g_ec600n_uart_ctx.tx_complete = true;
            return EC600N_ERR_TIMEOUT;
        }
    }

    return EC600N_OK;
}

/* -------------------------------------------------------------------------- */
/* ISR / Event Handlers                                                       */
/* -------------------------------------------------------------------------- */
void ec600n_uart_rx_event_cb(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart != g_ec600n_uart_ctx.huart) return;

    if (huart->hdmarx != NULL && huart->hdmarx->Init.Mode == DMA_CIRCULAR) {
        /* Circular Mode: calculate delta between current size and last position */
        if (size >= g_ec600n_uart_ctx.dma_rx_last_pos) {
            for (uint16_t i = g_ec600n_uart_ctx.dma_rx_last_pos; i < size; i++) {
                ec600n_uart_push(g_ec600n_uart_ctx.dma_rx_buf[i]);
            }
        } else {
            for (uint16_t i = g_ec600n_uart_ctx.dma_rx_last_pos; i < EC600N_DMA_RX_BUFFER_SIZE; i++) {
                ec600n_uart_push(g_ec600n_uart_ctx.dma_rx_buf[i]);
            }
            for (uint16_t i = 0; i < size; i++) {
                ec600n_uart_push(g_ec600n_uart_ctx.dma_rx_buf[i]);
            }
        }
        g_ec600n_uart_ctx.dma_rx_last_pos = size % EC600N_DMA_RX_BUFFER_SIZE;
    } else {
        /* Normal Mode: push new bytes and re-arm DMA immediately */
        for (uint16_t i = 0; i < size; i++) {
            ec600n_uart_push(g_ec600n_uart_ctx.dma_rx_buf[i]);
        }
        HAL_UARTEx_ReceiveToIdle_DMA(huart,
                                    g_ec600n_uart_ctx.dma_rx_buf,
                                    EC600N_DMA_RX_BUFFER_SIZE);
    }
}

void ec600n_uart_tx_cplt_cb(UART_HandleTypeDef *huart)
{
    if (huart == g_ec600n_uart_ctx.huart) {
        g_ec600n_uart_ctx.tx_complete = true;
    }
}

void ec600n_uart_error_cb(UART_HandleTypeDef *huart)
{
    if (huart != g_ec600n_uart_ctx.huart) return;

    /* Clear hardware error flags */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    /* Abort stale RX DMA state before re-arming so HAL_UARTEx_ReceiveToIdle_DMA never stalls with HAL_BUSY */
    HAL_UART_AbortReceive(huart);
    g_ec600n_uart_ctx.dma_rx_last_pos = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart,
                                     g_ec600n_uart_ctx.dma_rx_buf,
                                     EC600N_DMA_RX_BUFFER_SIZE) != HAL_OK) {
        HAL_UART_DMAStop(huart);
        HAL_UARTEx_ReceiveToIdle_DMA(huart,
                                     g_ec600n_uart_ctx.dma_rx_buf,
                                     EC600N_DMA_RX_BUFFER_SIZE);
    }
}
