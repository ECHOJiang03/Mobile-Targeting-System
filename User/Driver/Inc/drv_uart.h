/**
 * @file    drv_uart.h
 * @brief   UART 底层驱动接口（DMA 收发、IDLE 事件分发、硬件错误自动恢复与端口统计）
 */
#ifndef MTS_DRV_UART_H
#define MTS_DRV_UART_H

#include "usart.h"
#include <stdbool.h>
#include <stdint.h>

#define DRV_UART_PORT_COUNT (6U)

typedef enum
{
    DRV_UART_OK = 0U,
    DRV_UART_ERR_PARAM,
    DRV_UART_ERR_UNSUPPORTED,
    DRV_UART_ERR_BUSY,
    DRV_UART_ERR_HAL
} drv_uart_status_t;

typedef enum
{
    DRV_UART_RX_EVENT_IDLE = 0U,
    DRV_UART_RX_EVENT_TC,
    DRV_UART_RX_EVENT_HT,
    DRV_UART_RX_EVENT_UNKNOWN
} drv_uart_rx_event_t;

typedef struct
{
    uint32_t rx_bytes;
    uint32_t tx_ok_count;
    uint32_t tx_busy_count;
    uint32_t rx_err_count;
} drv_uart_stats_t;

typedef void (*drv_uart_rx_callback_ex_t)(UART_HandleTypeDef *huart,
                                          drv_uart_rx_event_t event,
                                          const uint8_t *data,
                                          uint16_t len,
                                          void *user_ctx);

int8_t drv_uart_get_port_index(USART_TypeDef *instance);
void drv_uart_init(void);

void drv_uart_send_byte_blocking(UART_HandleTypeDef *huart, uint8_t data);
void drv_uart_send_string_blocking(UART_HandleTypeDef *huart, const char *str, uint32_t timeout_ms);
void drv_uart_send_buffer_blocking(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len, uint32_t timeout_ms);
bool drv_uart_read_byte_blocking(UART_HandleTypeDef *huart, uint8_t *out, uint32_t timeout_ms);

bool drv_uart_is_tx_free(UART_HandleTypeDef *huart);
drv_uart_status_t drv_uart_send_dma_ex(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len);
bool drv_uart_send_dma(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len);

drv_uart_status_t drv_uart_receive_dma_start_ex(UART_HandleTypeDef *huart, uint8_t *p_buf, uint16_t max_len);
drv_uart_status_t drv_uart_receive_dma_stop_ex(UART_HandleTypeDef *huart);
drv_uart_status_t drv_uart_receive_dma_restart_ex(UART_HandleTypeDef *huart, uint8_t *p_buf, uint16_t max_len);
drv_uart_status_t drv_uart_disable_rx_dma_half_transfer_irq(UART_HandleTypeDef *huart);

drv_uart_status_t drv_uart_register_rx_callback(UART_HandleTypeDef *huart,
                                                drv_uart_rx_callback_ex_t callback,
                                                void *user_ctx);
drv_uart_status_t drv_uart_unregister_rx_callback(UART_HandleTypeDef *huart);
bool drv_uart_get_stats(UART_HandleTypeDef *huart, drv_uart_stats_t *out_stats);

#endif /* MTS_DRV_UART_H */
