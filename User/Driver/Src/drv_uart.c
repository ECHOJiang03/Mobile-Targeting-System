/**
 * @file    drv_uart.c
 * @brief   UART 底层驱动实现（DMA 收发、IDLE 事件路由与硬件错误自动恢复）
 */
#include "drv_uart.h"
#include <string.h>

typedef struct
{
    uint8_t *rx_dma_buf;
    uint16_t rx_dma_buf_len;
    bool rx_disable_ht;
    drv_uart_rx_callback_ex_t rx_cb;
    void *rx_user_ctx;
    drv_uart_stats_t stats;
} drv_uart_port_t;

static drv_uart_port_t s_uart_ports[DRV_UART_PORT_COUNT];

static drv_uart_status_t map_hal_status(HAL_StatusTypeDef hal_status)
{
    if (hal_status == HAL_OK)
    {
        return DRV_UART_OK;
    }
    return (hal_status == HAL_BUSY) ? DRV_UART_ERR_BUSY : DRV_UART_ERR_HAL;
}

static drv_uart_rx_event_t map_rx_event(HAL_UART_RxEventTypeTypeDef hal_event)
{
    switch (hal_event)
    {
    case HAL_UART_RXEVENT_IDLE:
        return DRV_UART_RX_EVENT_IDLE;
    case HAL_UART_RXEVENT_TC:
        return DRV_UART_RX_EVENT_TC;
    case HAL_UART_RXEVENT_HT:
        return DRV_UART_RX_EVENT_HT;
    default:
        return DRV_UART_RX_EVENT_UNKNOWN;
    }
}

int8_t drv_uart_get_port_index(USART_TypeDef *instance)
{
    if (instance == USART1) return 0;
    if (instance == USART2) return 1;
    if (instance == USART3) return 2;
    if (instance == UART4)  return 3;
    if (instance == UART5)  return 4;
    if (instance == USART6) return 5;
    return -1;
}

static drv_uart_port_t *resolve_port(UART_HandleTypeDef *huart)
{
    int8_t idx;

    if ((huart == NULL) || (huart->Instance == NULL))
    {
        return NULL;
    }

    idx = drv_uart_get_port_index(huart->Instance);
    return (idx >= 0) ? &s_uart_ports[(uint8_t)idx] : NULL;
}

void drv_uart_init(void)
{
    memset(s_uart_ports, 0, sizeof(s_uart_ports));
}

void drv_uart_send_byte_blocking(UART_HandleTypeDef *huart, uint8_t data)
{
    drv_uart_send_buffer_blocking(huart, &data, 1U, 10U);
}

void drv_uart_send_string_blocking(UART_HandleTypeDef *huart, const char *str, uint32_t timeout_ms)
{
    if ((huart != NULL) && (str != NULL))
    {
        drv_uart_send_buffer_blocking(huart, (const uint8_t *)str, (uint16_t)strlen(str), timeout_ms);
    }
}

void drv_uart_send_buffer_blocking(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if ((huart == NULL) || (buf == NULL) || (len == 0U))
    {
        return;
    }

    if (huart->gState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Transmit(huart, (uint8_t *)buf, len, timeout_ms);
    }
}

bool drv_uart_read_byte_blocking(UART_HandleTypeDef *huart, uint8_t *out, uint32_t timeout_ms)
{
    if ((huart == NULL) || (out == NULL))
    {
        return false;
    }
    return (HAL_UART_Receive(huart, out, 1U, timeout_ms) == HAL_OK);
}

bool drv_uart_is_tx_free(UART_HandleTypeDef *huart)
{
    return (huart != NULL) && (huart->gState == HAL_UART_STATE_READY);
}

drv_uart_status_t drv_uart_send_dma_ex(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len)
{
    drv_uart_port_t *port = resolve_port(huart);
    drv_uart_status_t status;

    if ((huart == NULL) || (buf == NULL) || (len == 0U))
    {
        return DRV_UART_ERR_PARAM;
    }

    if (!drv_uart_is_tx_free(huart))
    {
        if (port != NULL)
        {
            port->stats.tx_busy_count++;
        }
        return DRV_UART_ERR_BUSY;
    }

    status = map_hal_status(HAL_UART_Transmit_DMA(huart, (uint8_t *)buf, len));
    if ((status == DRV_UART_OK) && (port != NULL))
    {
        port->stats.tx_ok_count++;
    }
    return status;
}

bool drv_uart_send_dma(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len)
{
    return (drv_uart_send_dma_ex(huart, buf, len) == DRV_UART_OK);
}

drv_uart_status_t drv_uart_receive_dma_start_ex(UART_HandleTypeDef *huart, uint8_t *p_buf, uint16_t max_len)
{
    drv_uart_port_t *port = resolve_port(huart);
    drv_uart_status_t status;

    if ((huart == NULL) || (p_buf == NULL) || (max_len == 0U))
    {
        return DRV_UART_ERR_PARAM;
    }
    if (port == NULL)
    {
        return DRV_UART_ERR_UNSUPPORTED;
    }

    status = map_hal_status(HAL_UARTEx_ReceiveToIdle_DMA(huart, p_buf, max_len));
    if (status == DRV_UART_OK)
    {
        port->rx_dma_buf = p_buf;
        port->rx_dma_buf_len = max_len;
        if (port->rx_disable_ht && (huart->hdmarx != NULL))
        {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
    }
    return status;
}

drv_uart_status_t drv_uart_receive_dma_stop_ex(UART_HandleTypeDef *huart)
{
    drv_uart_port_t *port = resolve_port(huart);

    if (huart == NULL)
    {
        return DRV_UART_ERR_PARAM;
    }
    if (port == NULL)
    {
        return DRV_UART_ERR_UNSUPPORTED;
    }

    port->rx_dma_buf = NULL;
    port->rx_dma_buf_len = 0U;
    return map_hal_status(HAL_UART_AbortReceive(huart));
}

drv_uart_status_t drv_uart_receive_dma_restart_ex(UART_HandleTypeDef *huart, uint8_t *p_buf, uint16_t max_len)
{
    (void)drv_uart_receive_dma_stop_ex(huart);
    return drv_uart_receive_dma_start_ex(huart, p_buf, max_len);
}

drv_uart_status_t drv_uart_disable_rx_dma_half_transfer_irq(UART_HandleTypeDef *huart)
{
    drv_uart_port_t *port = resolve_port(huart);

    if ((huart == NULL) || (huart->hdmarx == NULL))
    {
        return DRV_UART_ERR_PARAM;
    }

    if (port != NULL)
    {
        port->rx_disable_ht = true;
    }
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    return DRV_UART_OK;
}

drv_uart_status_t drv_uart_register_rx_callback(UART_HandleTypeDef *huart,
                                                drv_uart_rx_callback_ex_t callback,
                                                void *user_ctx)
{
    drv_uart_port_t *port = resolve_port(huart);

    if (huart == NULL)
    {
        return DRV_UART_ERR_PARAM;
    }
    if (port == NULL)
    {
        return DRV_UART_ERR_UNSUPPORTED;
    }

    port->rx_cb = callback;
    port->rx_user_ctx = user_ctx;
    return DRV_UART_OK;
}

drv_uart_status_t drv_uart_unregister_rx_callback(UART_HandleTypeDef *huart)
{
    drv_uart_port_t *port = resolve_port(huart);

    if (huart == NULL)
    {
        return DRV_UART_ERR_PARAM;
    }
    if (port == NULL)
    {
        return DRV_UART_ERR_UNSUPPORTED;
    }

    port->rx_cb = NULL;
    port->rx_user_ctx = NULL;
    return DRV_UART_OK;
}

bool drv_uart_get_stats(UART_HandleTypeDef *huart, drv_uart_stats_t *out_stats)
{
    drv_uart_port_t *port = resolve_port(huart);

    if ((port == NULL) || (out_stats == NULL))
    {
        return false;
    }

    *out_stats = port->stats;
    return true;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    drv_uart_port_t *port = resolve_port(huart);
    uint16_t dispatch_len = Size;

    if (port == NULL)
    {
        return;
    }

    if ((port->rx_dma_buf_len > 0U) && (dispatch_len > port->rx_dma_buf_len))
    {
        dispatch_len = port->rx_dma_buf_len;
    }

    port->stats.rx_bytes += dispatch_len;

    if (port->rx_cb != NULL)
    {
        port->rx_cb(huart,
                    map_rx_event(HAL_UARTEx_GetRxEventType(huart)),
                    port->rx_dma_buf,
                    dispatch_len,
                    port->rx_user_ctx);
    }
}

/* 硬件通信异常（ORE/FE/NE/PE）自动清错并重启 ReceiveToIdle DMA，防止接收链路卡死 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    drv_uart_port_t *port = resolve_port(huart);

    if (port == NULL)
    {
        return;
    }

    port->stats.rx_err_count++;
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    if ((port->rx_dma_buf != NULL) && (port->rx_dma_buf_len > 0U))
    {
        (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, port->rx_dma_buf, port->rx_dma_buf_len);
        if (port->rx_disable_ht && (huart->hdmarx != NULL))
        {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
    }
}
