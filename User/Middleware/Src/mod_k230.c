/**
 * @file    mod_k230.c
 * @brief   K230 视觉串口协议模块实现
 *
 * 固定 12 字节帧格式：AA AA 06 [id1 err1_H err1_L id2 err2_H err2_L] xor 55 55
 * 接收链路：UART DMA IDLE 中断 -> 无锁 SPSC ring_buffer -> 任务侧批量拉取解析最新帧。
 */
#include "mod_k230.h"
#include "mod_uart_guard.h"
#include "common_checksum.h"
#include <string.h>

#define K230_HEADER_1            (0xAAU)
#define K230_HEADER_2            (0xAAU)
#define K230_PAYLOAD_LEN         (0x06U)
#define K230_TAIL_1              (0x55U)
#define K230_TAIL_2              (0x55U)
#define K230_CHECKSUM_OFFSET     (2U) /* [2..8] 共 7 字节参与 XOR */
#define K230_CHECKSUM_LEN        (7U)
#define K230_PARSE_CHUNK_SIZE    (64U)
#define K230_MAX_CHUNKS_PER_POLL (6U)

static mod_k230_ctx_t s_default_ctx;

static bool k230_is_ready(const mod_k230_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound && (ctx->bind.huart != NULL);
}

static bool k230_validate_frame(const mod_k230_ctx_t *ctx, const uint8_t *frame)
{
    uint8_t expected;

    if ((frame[0] != K230_HEADER_1) || (frame[1] != K230_HEADER_2) ||
        (frame[2] != K230_PAYLOAD_LEN) ||
        (frame[10] != K230_TAIL_1) || (frame[11] != K230_TAIL_2))
    {
        return false;
    }

    expected = common_checksum_xor_u8(&frame[K230_CHECKSUM_OFFSET], K230_CHECKSUM_LEN);
    return (ctx->bind.checksum_algo == MOD_K230_CHECKSUM_XOR) && (expected == frame[9]);
}

static void k230_resync(mod_k230_ctx_t *ctx)
{
    uint8_t remain = 0U;

    for (uint8_t i = 1U; i < MOD_K230_PROTO_FRAME_SIZE; i++)
    {
        if (ctx->parse_buf[i] == K230_HEADER_1)
        {
            if (i == (MOD_K230_PROTO_FRAME_SIZE - 1U))
            {
                ctx->parse_buf[0] = K230_HEADER_1;
                remain = 1U;
                break;
            }
            if (ctx->parse_buf[i + 1U] == K230_HEADER_2)
            {
                remain = (uint8_t)(MOD_K230_PROTO_FRAME_SIZE - i);
                memmove(ctx->parse_buf, &ctx->parse_buf[i], remain);
                break;
            }
        }
    }

    ctx->parse_len = remain;
    ctx->stats.resync_count++;
}

static bool k230_feed_byte(mod_k230_ctx_t *ctx, uint8_t byte, mod_k230_frame_data_t *out)
{
    if (ctx->parse_len == 0U)
    {
        if (byte == K230_HEADER_1)
        {
            ctx->parse_buf[0] = byte;
            ctx->parse_len = 1U;
        }
        return false;
    }

    if (ctx->parse_len == 1U)
    {
        if (byte == K230_HEADER_2)
        {
            ctx->parse_buf[1] = byte;
            ctx->parse_len = 2U;
        }
        else
        {
            ctx->parse_len = (byte == K230_HEADER_1) ? 1U : 0U;
        }
        return false;
    }

    ctx->parse_buf[ctx->parse_len++] = byte;
    if (ctx->parse_len < MOD_K230_PROTO_FRAME_SIZE)
    {
        return false;
    }

    if (k230_validate_frame(ctx, ctx->parse_buf))
    {
        out->motor1_id = ctx->parse_buf[3];
        out->err1 = (int16_t)(((uint16_t)ctx->parse_buf[4] << 8U) | ctx->parse_buf[5]);
        out->motor2_id = ctx->parse_buf[6];
        out->err2 = (int16_t)(((uint16_t)ctx->parse_buf[7] << 8U) | ctx->parse_buf[8]);
        out->timestamp_ms = osKernelGetTickCount();
        ctx->parse_len = 0U;
        ctx->stats.valid_frames++;
        return true;
    }

    ctx->stats.checksum_err_count++;
    k230_resync(ctx);
    return false;
}

static void k230_rx_isr_cb(UART_HandleTypeDef *huart,
                           drv_uart_rx_event_t event,
                           const uint8_t *data,
                           uint16_t len,
                           void *user_ctx)
{
    mod_k230_ctx_t *ctx = (mod_k230_ctx_t *)user_ctx;

    if (!k230_is_ready(ctx) || (ctx->bind.huart != huart) || (event == DRV_UART_RX_EVENT_HT))
    {
        return;
    }

    if ((data != NULL) && (len > 0U))
    {
        uint16_t copy_len = (len > MOD_K230_RX_DMA_BUF_SIZE) ? MOD_K230_RX_DMA_BUF_SIZE : len;
        (void)ring_buffer_write(&ctx->rx_rb, data, copy_len);
    }

    (void)drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_dma_buf, MOD_K230_RX_DMA_BUF_SIZE);
}

mod_k230_ctx_t *mod_k230_get_default_ctx(void)
{
    return &s_default_ctx;
}

bool mod_k230_ctx_init(mod_k230_ctx_t *ctx, const mod_k230_bind_t *bind)
{
    if (ctx == NULL)
    {
        return false;
    }

    if (ctx->inited && ctx->bound)
    {
        mod_k230_unbind(ctx);
    }

    memset(ctx, 0, sizeof(*ctx));
    (void)ring_buffer_init(&ctx->rx_rb, ctx->rx_ring_storage, MOD_K230_RX_RING_BUF_SIZE);
    ctx->inited = true;

    return (bind != NULL) ? mod_k230_bind(ctx, bind) : true;
}

bool mod_k230_bind(mod_k230_ctx_t *ctx, const mod_k230_bind_t *bind)
{
    if ((ctx == NULL) || !ctx->inited || (bind == NULL) || (bind->huart == NULL))
    {
        return false;
    }

    if (ctx->bound)
    {
        mod_k230_unbind(ctx);
    }

    if (!mod_uart_guard_claim(bind->huart, MOD_UART_OWNER_K230, ctx))
    {
        return false;
    }

    ctx->bind = *bind;
    ring_buffer_reset(&ctx->rx_rb);
    ctx->parse_len = 0U;

    if (drv_uart_register_rx_callback(ctx->bind.huart, k230_rx_isr_cb, ctx) != DRV_UART_OK)
    {
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_K230, ctx);
        return false;
    }

    (void)drv_uart_disable_rx_dma_half_transfer_irq(ctx->bind.huart);
    if (drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_dma_buf, MOD_K230_RX_DMA_BUF_SIZE) != DRV_UART_OK)
    {
        (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_K230, ctx);
        return false;
    }

    ctx->bound = true;
    return true;
}

void mod_k230_unbind(mod_k230_ctx_t *ctx)
{
    if (!k230_is_ready(ctx))
    {
        return;
    }

    (void)drv_uart_receive_dma_stop_ex(ctx->bind.huart);
    (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
    (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_K230, ctx);
    ctx->bound = false;
}

bool mod_k230_is_bound(const mod_k230_ctx_t *ctx)
{
    return k230_is_ready(ctx);
}

bool mod_k230_send_bytes(mod_k230_ctx_t *ctx, const uint8_t *data, uint16_t len)
{
    bool ok;

    if (!k230_is_ready(ctx) || (data == NULL) || (len == 0U) || (len > MOD_K230_TX_BUF_SIZE))
    {
        return false;
    }

    if ((ctx->bind.tx_mutex != NULL) &&
        (osMutexAcquire(ctx->bind.tx_mutex, MOD_K230_TX_MUTEX_TIMEOUT_MS) != osOK))
    {
        return false;
    }

    memcpy(ctx->tx_buf, data, len);
    ok = (drv_uart_send_dma_ex(ctx->bind.huart, ctx->tx_buf, len) == DRV_UART_OK);

    if (ctx->bind.tx_mutex != NULL)
    {
        (void)osMutexRelease(ctx->bind.tx_mutex);
    }
    return ok;
}

void mod_k230_clear_rx_buffer(mod_k230_ctx_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }
    ring_buffer_reset(&ctx->rx_rb);
    ctx->parse_len = 0U;
}

bool mod_k230_get_latest_frame(mod_k230_ctx_t *ctx, mod_k230_frame_data_t *out_frame)
{
    uint8_t chunk[K230_PARSE_CHUNK_SIZE];
    mod_k230_frame_data_t latest;
    bool found = false;

    if (!k230_is_ready(ctx) || (out_frame == NULL))
    {
        return false;
    }

    for (uint8_t batch = 0U; batch < K230_MAX_CHUNKS_PER_POLL; batch++)
    {
        uint16_t n = ring_buffer_read(&ctx->rx_rb, chunk, sizeof(chunk));
        if (n == 0U)
        {
            break;
        }
        for (uint16_t i = 0U; i < n; i++)
        {
            if (k230_feed_byte(ctx, chunk[i], &latest))
            {
                found = true;
            }
        }
    }

    ctx->stats.ring_overflow_count = ctx->rx_rb.overflow_count;

    if (found)
    {
        *out_frame = latest;
    }
    return found;
}

bool mod_k230_get_stats(const mod_k230_ctx_t *ctx, mod_k230_stats_t *out_stats)
{
    if ((ctx == NULL) || (out_stats == NULL))
    {
        return false;
    }
    *out_stats = ctx->stats;
    out_stats->ring_overflow_count = ctx->rx_rb.overflow_count;
    return true;
}
