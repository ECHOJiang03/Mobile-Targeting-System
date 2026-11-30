/**
 * @file    drv_uart.c
 * @brief   UART 底层驱动实现（DMA 收发、IDLE 事件路由与硬件错误自动恢复）
 */
#include "drv_uart.h"
#include <string.h>

typedef struct
{
    uint8_t *rx_dma_buf;               /* 当前绑定的 DMA 接收缓冲区 */
    uint16_t rx_dma_buf_len;           /* DMA 接收缓冲区容量 */
    bool rx_disable_ht;                /* 是否屏蔽半传输中断 */
    drv_uart_rx_callback_ex_t rx_cb;   /* 上层注册的接收回调 */
    void *rx_user_ctx;                 /* 回调透传上下文 */
    drv_uart_stats_t stats;            /* 端口收发与错误统计 */
} drv_uart_port_t;

static drv_uart_port_t s_uart_ports[DRV_UART_PORT_COUNT];

/* HAL 状态码转驱动状态码 */
static drv_uart_status_t map_hal_status(HAL_StatusTypeDef hal_status)
{
    drv_uart_status_t ret = DRV_UART_ERR_HAL;

    if (hal_status == HAL_OK)
        ret = DRV_UART_OK;
    else if (hal_status == HAL_BUSY)
        ret = DRV_UART_ERR_BUSY;

    return ret;
}

/* HAL 接收事件类型转驱动事件类型 */
static drv_uart_rx_event_t map_rx_event(HAL_UART_RxEventTypeTypeDef hal_event)
{
    drv_uart_rx_event_t ret = DRV_UART_RX_EVENT_UNKNOWN;

    switch (hal_event)
    {
    case HAL_UART_RXEVENT_IDLE:
        ret = DRV_UART_RX_EVENT_IDLE;
        break;
    case HAL_UART_RXEVENT_TC:
        ret = DRV_UART_RX_EVENT_TC;
        break;
    case HAL_UART_RXEVENT_HT:
        ret = DRV_UART_RX_EVENT_HT;
        break;
    default:
        break;
    }

    return ret;
}

/* 将 STM32 UART 外设地址映射为固定端口索引 [0..5] */
int8_t drv_uart_get_port_index(USART_TypeDef *instance)
{
    int8_t idx = -1;

    if (instance == USART1)      idx = 0;
    else if (instance == USART2) idx = 1;
    else if (instance == USART3) idx = 2;
    else if (instance == UART4)  idx = 3;
    else if (instance == UART5)  idx = 4;
    else if (instance == USART6) idx = 5;

    return idx;
}

/* 根据 HAL 句柄获取内部端口上下文 */
static drv_uart_port_t *resolve_port(UART_HandleTypeDef *huart)
{
    drv_uart_port_t *port = NULL;

    if ((huart != NULL) && (huart->Instance != NULL))
    {
        int8_t idx = drv_uart_get_port_index(huart->Instance);
        if (idx >= 0)
            port = &s_uart_ports[(uint8_t)idx];
    }

    return port;
}

/* 清零所有 UART 端口驱动状态 */
void drv_uart_init(void)
{
    memset(s_uart_ports, 0, sizeof(s_uart_ports));
}

/* 阻塞发送单字节 */
void drv_uart_send_byte_blocking(UART_HandleTypeDef *huart, uint8_t data)
{
    drv_uart_send_buffer_blocking(huart, &data, 1U, 10U);
}

/* 阻塞发送以 '\0' 结尾的字符串 */
void drv_uart_send_string_blocking(UART_HandleTypeDef *huart, const char *str, uint32_t timeout_ms)
{
    if ((huart != NULL) && (str != NULL))
        drv_uart_send_buffer_blocking(huart, (const uint8_t *)str, (uint16_t)strlen(str), timeout_ms);
}

/* 阻塞发送指定长度缓冲区 */
void drv_uart_send_buffer_blocking(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if ((huart != NULL) && (buf != NULL) && (len > 0U) && (huart->gState == HAL_UART_STATE_READY))
        (void)HAL_UART_Transmit(huart, (uint8_t *)buf, len, timeout_ms);
}

/* 阻塞读取单字节 */
bool drv_uart_read_byte_blocking(UART_HandleTypeDef *huart, uint8_t *out, uint32_t timeout_ms)
{
    bool ret = false;

    if ((huart != NULL) && (out != NULL))
        ret = (HAL_UART_Receive(huart, out, 1U, timeout_ms) == HAL_OK);

    return ret;
}

/* 查询发送通道是否空闲 */
bool drv_uart_is_tx_free(UART_HandleTypeDef *huart)
{
    return (huart != NULL) && (huart->gState == HAL_UART_STATE_READY);
}

/* 启动非阻塞 DMA 发送并更新端口统计 */
drv_uart_status_t drv_uart_send_dma_ex(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len)
{
    drv_uart_status_t ret = DRV_UART_ERR_PARAM;
    drv_uart_port_t *port = resolve_port(huart);

    if ((huart != NULL) && (buf != NULL) && (len > 0U))
    {
        if (!drv_uart_is_tx_free(huart))
        {
            if (port != NULL)
                port->stats.tx_busy_count++;
            ret = DRV_UART_ERR_BUSY;
        }
        else
        {
            ret = map_hal_status(HAL_UART_Transmit_DMA(huart, (uint8_t *)buf, len));
            if ((ret == DRV_UART_OK) && (port != NULL))
                port->stats.tx_ok_count++;
        }
    }

    return ret;
}

/* DMA 发送（布尔返回值封装） */
bool drv_uart_send_dma(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len)
{
    return (drv_uart_send_dma_ex(huart, buf, len) == DRV_UART_OK);
}

/* 启动 ReceiveToIdle DMA 接收 */
drv_uart_status_t drv_uart_receive_dma_start_ex(UART_HandleTypeDef *huart, uint8_t *p_buf, uint16_t max_len)
{
    drv_uart_status_t ret = DRV_UART_ERR_PARAM;
    drv_uart_port_t *port = resolve_port(huart);

    if ((huart != NULL) && (p_buf != NULL) && (max_len > 0U))
    {
        if (port == NULL)
            ret = DRV_UART_ERR_UNSUPPORTED;
        else
        {
            ret = map_hal_status(HAL_UARTEx_ReceiveToIdle_DMA(huart, p_buf, max_len));
            if (ret == DRV_UART_OK)
            {
                port->rx_dma_buf = p_buf;
                port->rx_dma_buf_len = max_len;
                if (port->rx_disable_ht && (huart->hdmarx != NULL))
                    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
            }
        }
    }

    return ret;
}

/* 停止 DMA 接收并清除缓存记录 */
drv_uart_status_t drv_uart_receive_dma_stop_ex(UART_HandleTypeDef *huart)
{
    drv_uart_status_t ret = DRV_UART_ERR_PARAM;
    drv_uart_port_t *port = resolve_port(huart);

    if (huart != NULL)
    {
        if (port == NULL)
            ret = DRV_UART_ERR_UNSUPPORTED;
        else
        {
            port->rx_dma_buf = NULL;
            port->rx_dma_buf_len = 0U;
            ret = map_hal_status(HAL_UART_AbortReceive(huart));
        }
    }

    return ret;
}

/* 重启 ReceiveToIdle DMA 接收 */
drv_uart_status_t drv_uart_receive_dma_restart_ex(UART_HandleTypeDef *huart, uint8_t *p_buf, uint16_t max_len)
{
    (void)drv_uart_receive_dma_stop_ex(huart);
    return drv_uart_receive_dma_start_ex(huart, p_buf, max_len);
}

/* 关闭接收 DMA 半传输中断（仅保留 IDLE 与 TC 事件） */
drv_uart_status_t drv_uart_disable_rx_dma_half_transfer_irq(UART_HandleTypeDef *huart)
{
    drv_uart_status_t ret = DRV_UART_ERR_PARAM;
    drv_uart_port_t *port = resolve_port(huart);

    if ((huart != NULL) && (huart->hdmarx != NULL))
    {
        if (port != NULL)
            port->rx_disable_ht = true;
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        ret = DRV_UART_OK;
    }

    return ret;
}

/* 注册上层接收回调与用户上下文 */
drv_uart_status_t drv_uart_register_rx_callback(UART_HandleTypeDef *huart,
                                                drv_uart_rx_callback_ex_t callback,
                                                void *user_ctx)
{
    drv_uart_status_t ret = DRV_UART_ERR_PARAM;
    drv_uart_port_t *port = resolve_port(huart);

    if (huart != NULL)
    {
        if (port == NULL)
            ret = DRV_UART_ERR_UNSUPPORTED;
        else
        {
            port->rx_cb = callback;
            port->rx_user_ctx = user_ctx;
            ret = DRV_UART_OK;
        }
    }

    return ret;
}

/* 注销接收回调 */
drv_uart_status_t drv_uart_unregister_rx_callback(UART_HandleTypeDef *huart)
{
    drv_uart_status_t ret = DRV_UART_ERR_PARAM;
    drv_uart_port_t *port = resolve_port(huart);

    if (huart != NULL)
    {
        if (port == NULL)
            ret = DRV_UART_ERR_UNSUPPORTED;
        else
        {
            port->rx_cb = NULL;
            port->rx_user_ctx = NULL;
            ret = DRV_UART_OK;
        }
    }

    return ret;
}

/* 读取指定端口的收发与错误统计快照 */
bool drv_uart_get_stats(UART_HandleTypeDef *huart, drv_uart_stats_t *out_stats)
{
    bool ret = false;
    drv_uart_port_t *port = resolve_port(huart);

    if ((port != NULL) && (out_stats != NULL))
    {
        *out_stats = port->stats;
        ret = true;
    }

    return ret;
}

/* HAL 接收事件回调：分发给已注册的协议层回调 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    drv_uart_port_t *port = resolve_port(huart);

    if (port != NULL)
    {
        uint16_t dispatch_len = Size;

        if ((port->rx_dma_buf_len > 0U) && (dispatch_len > port->rx_dma_buf_len))
            dispatch_len = port->rx_dma_buf_len;

        port->stats.rx_bytes += dispatch_len;

        if (port->rx_cb != NULL)
            port->rx_cb(huart,
                        map_rx_event(HAL_UARTEx_GetRxEventType(huart)),
                        port->rx_dma_buf,
                        dispatch_len,
                        port->rx_user_ctx);
    }
}

/* HAL 错误回调：清除 ORE/FE/NE/PE 标志并自动重启 DMA 接收，防止干扰导致链路卡死 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    drv_uart_port_t *port = resolve_port(huart);

    if (port != NULL)
    {
        port->stats.rx_err_count++;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);

        if ((port->rx_dma_buf != NULL) && (port->rx_dma_buf_len > 0U))
        {
            (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, port->rx_dma_buf, port->rx_dma_buf_len);
            if (port->rx_disable_ht && (huart->hdmarx != NULL))
                __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
    }
}
