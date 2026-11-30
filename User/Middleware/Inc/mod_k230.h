/**
 * @file    mod_k230.h
 * @brief   K230 视觉串口协议模块接口（无锁环形缓冲 + 帧时间戳 + 校验统计）
 */
#ifndef MTS_MOD_K230_H
#define MTS_MOD_K230_H

#include "drv_uart.h"
#include "ring_buffer.h"
#include "cmsis_os2.h"
#include <stdbool.h>
#include <stdint.h>

#define MOD_K230_RX_DMA_BUF_SIZE         (128U)
#define MOD_K230_RX_RING_BUF_SIZE        (512U) /* 须为 2 的幂次 */
#define MOD_K230_TX_BUF_SIZE             (128U)
#define MOD_K230_PROTO_FRAME_SIZE        (12U)
#define MOD_K230_TX_MUTEX_TIMEOUT_MS     (5U)

typedef enum
{
    MOD_K230_CHECKSUM_XOR = 0U
} mod_k230_checksum_algo_t;

typedef struct
{
    uint8_t motor1_id;
    int16_t err1;
    uint8_t motor2_id;
    int16_t err2;
    uint32_t timestamp_ms; /* 帧解码时刻（RTOS tick ms），用于上层新鲜度超时判断 */
} mod_k230_frame_data_t;

typedef struct
{
    uint32_t valid_frames;
    uint32_t checksum_err_count;
    uint32_t resync_count;
    uint32_t ring_overflow_count;
} mod_k230_stats_t;

typedef struct
{
    UART_HandleTypeDef *huart;
    osMutexId_t tx_mutex;
    mod_k230_checksum_algo_t checksum_algo;
} mod_k230_bind_t;

typedef struct
{
    bool inited;
    bool bound;
    mod_k230_bind_t bind;

    uint8_t rx_dma_buf[MOD_K230_RX_DMA_BUF_SIZE];
    uint8_t rx_ring_storage[MOD_K230_RX_RING_BUF_SIZE];
    ring_buffer_t rx_rb;

    uint8_t tx_buf[MOD_K230_TX_BUF_SIZE];
    uint8_t parse_buf[MOD_K230_PROTO_FRAME_SIZE];
    uint8_t parse_len;

    mod_k230_stats_t stats;
} mod_k230_ctx_t;

mod_k230_ctx_t *mod_k230_get_default_ctx(void);
bool mod_k230_ctx_init(mod_k230_ctx_t *ctx, const mod_k230_bind_t *bind);
bool mod_k230_bind(mod_k230_ctx_t *ctx, const mod_k230_bind_t *bind);
void mod_k230_unbind(mod_k230_ctx_t *ctx);
bool mod_k230_is_bound(const mod_k230_ctx_t *ctx);

bool mod_k230_send_bytes(mod_k230_ctx_t *ctx, const uint8_t *data, uint16_t len);
void mod_k230_clear_rx_buffer(mod_k230_ctx_t *ctx);
bool mod_k230_get_latest_frame(mod_k230_ctx_t *ctx, mod_k230_frame_data_t *out_frame);
bool mod_k230_get_stats(const mod_k230_ctx_t *ctx, mod_k230_stats_t *out_stats);

#endif /* MTS_MOD_K230_H */
