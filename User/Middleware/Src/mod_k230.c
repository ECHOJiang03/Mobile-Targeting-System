/**
 * @file    mod_k230.c
 * @brief   K230 视觉串口协议模块实现（固定 12 字节帧 + 无锁环形缓冲 + 帧时间戳）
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
#define K230_CHECKSUM_OFFSET     (2U) /* [2..8] 共 7 字节参与 XOR 校验 */
#define K230_CHECKSUM_LEN        (7U)
#define K230_PARSE_CHUNK_SIZE    (64U)
#define K230_MAX_CHUNKS_PER_POLL (6U)

static mod_k230_ctx_t s_default_ctx;

/* 判断 K230 上下文是否已初始化且完成串口绑定 */
static bool k230_is_ready(const mod_k230_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound && (ctx->bind.huart != NULL);
}

/* 校验 12 字节协议帧头、帧尾及 XOR 校验和 */
static bool k230_validate_frame(const mod_k230_ctx_t *ctx, const uint8_t *frame)
{
    bool valid = false;

    if ((frame[0] == K230_HEADER_1) && (frame[1] == K230_HEADER_2) &&
        (frame[2] == K230_PAYLOAD_LEN) &&
        (frame[10] == K230_TAIL_1) && (frame[11] == K230_TAIL_2))
    {
        uint8_t expected = common_checksum_xor_u8(&frame[K230_CHECKSUM_OFFSET], K230_CHECKSUM_LEN);
        valid = (ctx->bind.checksum_algo == MOD_K230_CHECKSUM_XOR) && (expected == frame[9]);
    }

    return valid;
}

/* 校验失败后在当前帧缓存内重新搜索帧头 AA AA 完成重同步 */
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

/* 向协议解析状态机喂入单字节，解析出完整有效帧时返回 true */
static bool k230_feed_byte(mod_k230_ctx_t *ctx, uint8_t byte, mod_k230_frame_data_t *out)
{
    bool got_frame = false;

    if (ctx->parse_len == 0U)
    {
        if (byte == K230_HEADER_1)
        {
            ctx->parse_buf[0] = byte;
            ctx->parse_len = 1U;
        }
    }
    else if (ctx->parse_len == 1U)
    {
        if (byte == K230_HEADER_2)
        {
            ctx->parse_buf[1] = byte;
            ctx->parse_len = 2U;
        }
        else
            ctx->parse_len = (byte == K230_HEADER_1) ? 1U : 0U;
    }
    else
    {
        ctx->parse_buf[ctx->parse_len++] = byte;
        if (ctx->parse_len >= MOD_K230_PROTO_FRAME_SIZE)
        {
            if (k230_validate_frame(ctx, ctx->parse_buf))
            {
                out->motor1_id = ctx->parse_buf[3];
                out->err1 = (int16_t)(((uint16_t)ctx->parse_buf[4] << 8U) | ctx->parse_buf[5]);
                out->motor2_id = ctx->parse_buf[6];
                out->err2 = (int16_t)(((uint16_t)ctx->parse_buf[7] << 8U) | ctx->parse_buf[8]);
                out->timestamp_ms = osKernelGetTickCount();
                ctx->parse_len = 0U;
                ctx->stats.valid_frames++;
                got_frame = true;
            }
            else
            {
                ctx->stats.checksum_err_count++;
                k230_resync(ctx);
            }
        }
    }

    return got_frame;
}

/* UART DMA 接收中断回调：整块写入无锁环形缓冲并重启 DMA 接收 */
static void k230_rx_isr_cb(UART_HandleTypeDef *huart,
                           drv_uart_rx_event_t event,
                           const uint8_t *data,
                           uint16_t len,
                           void *user_ctx)
{
    mod_k230_ctx_t *ctx = (mod_k230_ctx_t *)user_ctx;

    if (k230_is_ready(ctx) && (ctx->bind.huart == huart) && (event != DRV_UART_RX_EVENT_HT))
    {
        if ((data != NULL) && (len > 0U))
        {
            uint16_t copy_len = (len > MOD_K230_RX_DMA_BUF_SIZE) ? MOD_K230_RX_DMA_BUF_SIZE : len;
            (void)ring_buffer_write(&ctx->rx_rb, data, copy_len);
        }

        (void)drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_dma_buf, MOD_K230_RX_DMA_BUF_SIZE);
    }
}

/* 获取默认 K230 模块上下文 */
mod_k230_ctx_t *mod_k230_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化 K230 上下文与接收环形缓冲，可选立即绑定串口 */
bool mod_k230_ctx_init(mod_k230_ctx_t *ctx, const mod_k230_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        if (ctx->inited && ctx->bound)
            mod_k230_unbind(ctx);

        memset(ctx, 0, sizeof(*ctx));
        (void)ring_buffer_init(&ctx->rx_rb, ctx->rx_ring_storage, MOD_K230_RX_RING_BUF_SIZE);
        ctx->inited = true;
        ret = (bind != NULL) ? mod_k230_bind(ctx, bind) : true;
    }

    return ret;
}

/* 绑定 K230 串口、注册回调并启动 DMA IDLE 接收 */
bool mod_k230_bind(mod_k230_ctx_t *ctx, const mod_k230_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) && (bind->huart != NULL))
    {
        if (ctx->bound)
            mod_k230_unbind(ctx);

        if (mod_uart_guard_claim(bind->huart, MOD_UART_OWNER_K230, ctx))
        {
            ctx->bind = *bind;
            ring_buffer_reset(&ctx->rx_rb);
            ctx->parse_len = 0U;

            if (drv_uart_register_rx_callback(ctx->bind.huart, k230_rx_isr_cb, ctx) == DRV_UART_OK)
            {
                (void)drv_uart_disable_rx_dma_half_transfer_irq(ctx->bind.huart);
                if (drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_dma_buf, MOD_K230_RX_DMA_BUF_SIZE) == DRV_UART_OK)
                {
                    ctx->bound = true;
                    ret = true;
                }
                else
                    (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
            }

            if (!ret)
                (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_K230, ctx);
        }
    }

    return ret;
}

/* 停止 DMA 接收并释放 UART 端口归属权 */
void mod_k230_unbind(mod_k230_ctx_t *ctx)
{
    if (k230_is_ready(ctx))
    {
        (void)drv_uart_receive_dma_stop_ex(ctx->bind.huart);
        (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_K230, ctx);
        ctx->bound = false;
    }
}

/* 查询 K230 通道是否已就绪 */
bool mod_k230_is_bound(const mod_k230_ctx_t *ctx)
{
    return k230_is_ready(ctx);
}

/* 通过 DMA 向 K230 发送原始字节流 */
bool mod_k230_send_bytes(mod_k230_ctx_t *ctx, const uint8_t *data, uint16_t len)
{
    bool ok = false;

    if (k230_is_ready(ctx) && (data != NULL) && (len > 0U) && (len <= MOD_K230_TX_BUF_SIZE))
    {
        bool locked = (ctx->bind.tx_mutex == NULL) ||
                      (osMutexAcquire(ctx->bind.tx_mutex, MOD_K230_TX_MUTEX_TIMEOUT_MS) == osOK);

        if (locked)
        {
            memcpy(ctx->tx_buf, data, len);
            ok = (drv_uart_send_dma_ex(ctx->bind.huart, ctx->tx_buf, len) == DRV_UART_OK);

            if (ctx->bind.tx_mutex != NULL)
                (void)osMutexRelease(ctx->bind.tx_mutex);
        }
    }

    return ok;
}

/* 清空接收环形缓冲与解析状态机 */
void mod_k230_clear_rx_buffer(mod_k230_ctx_t *ctx)
{
    if (ctx != NULL)
    {
        ring_buffer_reset(&ctx->rx_rb);
        ctx->parse_len = 0U;
    }
}

/* 批量消费环形缓冲并返回最新一帧有效视觉误差数据 */
bool mod_k230_get_latest_frame(mod_k230_ctx_t *ctx, mod_k230_frame_data_t *out_frame)
{
    bool found = false;

    if (k230_is_ready(ctx) && (out_frame != NULL))
    {
        uint8_t chunk[K230_PARSE_CHUNK_SIZE];
        mod_k230_frame_data_t latest;

        for (uint8_t batch = 0U; batch < K230_MAX_CHUNKS_PER_POLL; batch++)
        {
            uint16_t n = ring_buffer_read(&ctx->rx_rb, chunk, sizeof(chunk));
            if (n == 0U)
                break;

            for (uint16_t i = 0U; i < n; i++)
                if (k230_feed_byte(ctx, chunk[i], &latest))
                    found = true;
        }

        ctx->stats.ring_overflow_count = ctx->rx_rb.overflow_count;
        if (found)
            *out_frame = latest;
    }

    return found;
}

/* 读取协议解析健康度统计（有效帧、校验错、重同步与溢出计数） */
bool mod_k230_get_stats(const mod_k230_ctx_t *ctx, mod_k230_stats_t *out_stats)
{
    bool ret = false;

    if ((ctx != NULL) && (out_stats != NULL))
    {
        *out_stats = ctx->stats;
        out_stats->ring_overflow_count = ctx->rx_rb.overflow_count;
        ret = true;
    }

    return ret;
}
