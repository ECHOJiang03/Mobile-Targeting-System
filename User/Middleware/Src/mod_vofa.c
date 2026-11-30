/**
 * @file    mod_vofa.c
 * @brief   VOFA 串口调试协议模块实现（FireWater 波形上报 + 指令接收）
 */
#include "mod_vofa.h"
#include "mod_uart_guard.h"
#include "common_str.h"
#include "rtos_critical.h"
#include <string.h>

typedef struct
{
    const char *text;  /* 上位机命令字符串 */
    vofa_cmd_id_t cmd; /* 对应命令枚举 */
} vofa_cmd_entry_t;

static mod_vofa_ctx_t s_default_ctx;

static const vofa_cmd_entry_t s_cmd_table[] = {
    {"start", VOFA_CMD_START},
    {"stop",  VOFA_CMD_STOP}
};

/* 判断 VOFA 上下文是否已就绪 */
static bool vofa_is_ready(const mod_vofa_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound && (ctx->bind.huart != NULL);
}

/* 向发送缓冲安全追加字符串 */
static bool vofa_append_str(char *dst, uint16_t cap, uint16_t *pos, const char *src)
{
    bool ok = false;
    size_t len = strlen(src);

    if ((*pos + len + 1U) <= cap)
    {
        memcpy(&dst[*pos], src, len);
        *pos = (uint16_t)(*pos + len);
        dst[*pos] = '\0';
        ok = true;
    }

    return ok;
}

/* 提交当前发送缓冲至 UART DMA */
static bool vofa_tx_submit(mod_vofa_ctx_t *ctx, uint16_t len)
{
    bool ok = false;

    if (vofa_is_ready(ctx) && (len > 0U))
        ok = (drv_uart_send_dma_ex(ctx->bind.huart, (const uint8_t *)ctx->tx_buf, len) == DRV_UART_OK);

    return ok;
}

/* UART DMA 接收回调：匹配上位机文本指令并重启 DMA */
static void vofa_rx_isr_cb(UART_HandleTypeDef *huart,
                           drv_uart_rx_event_t event,
                           const uint8_t *data,
                           uint16_t len,
                           void *user_ctx)
{
    mod_vofa_ctx_t *ctx = (mod_vofa_ctx_t *)user_ctx;

    if (vofa_is_ready(ctx) && (ctx->bind.huart == huart) && (event != DRV_UART_RX_EVENT_HT))
    {
        if ((data != NULL) && (len > 0U))
        {
            char rx_str[MOD_VOFA_RX_BUF_SIZE];
            uint16_t copy_len = (len >= sizeof(rx_str)) ? (uint16_t)(sizeof(rx_str) - 1U) : len;

            memcpy(rx_str, data, copy_len);
            rx_str[copy_len] = '\0';

            for (size_t i = 0U; i < (sizeof(s_cmd_table) / sizeof(s_cmd_table[0])); i++)
            {
                if (strstr(rx_str, s_cmd_table[i].text) != NULL)
                {
                    ctx->last_cmd = s_cmd_table[i].cmd;
                    break;
                }
            }
        }

        (void)drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_buf, MOD_VOFA_RX_BUF_SIZE);
    }
}

/* 获取默认 VOFA 上下文 */
mod_vofa_ctx_t *mod_vofa_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化 VOFA 上下文，可选立即绑定串口 */
bool mod_vofa_ctx_init(mod_vofa_ctx_t *ctx, const mod_vofa_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        if (ctx->inited && ctx->bound)
            mod_vofa_unbind(ctx);

        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_vofa_bind(ctx, bind) : true;
    }

    return ret;
}

/* 绑定 VOFA 串口并启动 DMA 接收 */
bool mod_vofa_bind(mod_vofa_ctx_t *ctx, const mod_vofa_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) && (bind->huart != NULL))
    {
        if (ctx->bound)
            mod_vofa_unbind(ctx);

        if (mod_uart_guard_claim(bind->huart, MOD_UART_OWNER_VOFA, ctx))
        {
            ctx->bind = *bind;
            ctx->last_cmd = VOFA_CMD_NONE;

            if (drv_uart_register_rx_callback(ctx->bind.huart, vofa_rx_isr_cb, ctx) == DRV_UART_OK)
            {
                (void)drv_uart_disable_rx_dma_half_transfer_irq(ctx->bind.huart);
                if (drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_buf, MOD_VOFA_RX_BUF_SIZE) == DRV_UART_OK)
                {
                    ctx->bound = true;
                    ret = true;
                }
                else
                    (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
            }

            if (!ret)
                (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_VOFA, ctx);
        }
    }

    return ret;
}

/* 解绑 VOFA 串口并释放端口归属权 */
void mod_vofa_unbind(mod_vofa_ctx_t *ctx)
{
    if (vofa_is_ready(ctx))
    {
        (void)drv_uart_receive_dma_stop_ex(ctx->bind.huart);
        (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_VOFA, ctx);
        ctx->bound = false;
    }
}

/* 查询 VOFA 通道是否已就绪 */
bool mod_vofa_is_bound(const mod_vofa_ctx_t *ctx)
{
    return vofa_is_ready(ctx);
}

/* 读取并清空最近一次解析到的上位机命令 */
vofa_cmd_id_t mod_vofa_get_command_ctx(mod_vofa_ctx_t *ctx)
{
    vofa_cmd_id_t cmd = VOFA_CMD_NONE;

    if (vofa_is_ready(ctx))
    {
        rtos_crit_state_t crit = rtos_critical_enter();
        cmd = ctx->last_cmd;
        ctx->last_cmd = VOFA_CMD_NONE;
        rtos_critical_exit(crit);
    }

    return cmd;
}

/* 按 FireWater 格式（tag:v1,v2,...\n）发送浮点波形数组 */
bool mod_vofa_send_float_ctx(mod_vofa_ctx_t *ctx, const char *tag, const float *arr, uint16_t n)
{
    bool ok = false;

    if (vofa_is_ready(ctx) && (arr != NULL) && (n > 0U))
    {
        bool locked = (ctx->bind.tx_mutex == NULL) ||
                      (osMutexAcquire(ctx->bind.tx_mutex, MOD_VOFA_TX_MUTEX_TIMEOUT_MS) == osOK);

        if (locked)
        {
            uint16_t pos = 0U;
            char num_buf[24];
            bool fmt_ok = true;

            if ((tag != NULL) && (tag[0] != '\0'))
                fmt_ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, tag) &&
                         vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ":");

            for (uint16_t i = 0U; fmt_ok && (i < n); i++)
            {
                if (i > 0U)
                    fmt_ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ",");
                if (fmt_ok)
                    fmt_ok = common_float_to_str(arr[i], num_buf, sizeof(num_buf)) &&
                             vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, num_buf);
            }

            if (fmt_ok)
                ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, "\n") &&
                     vofa_tx_submit(ctx, pos);

            if (ctx->bind.tx_mutex != NULL)
                (void)osMutexRelease(ctx->bind.tx_mutex);
        }
    }

    return ok;
}

/* 按 FireWater 格式发送有符号整型波形数组 */
bool mod_vofa_send_int_ctx(mod_vofa_ctx_t *ctx, const char *tag, const int32_t *arr, uint16_t n)
{
    bool ok = false;

    if (vofa_is_ready(ctx) && (arr != NULL) && (n > 0U))
    {
        bool locked = (ctx->bind.tx_mutex == NULL) ||
                      (osMutexAcquire(ctx->bind.tx_mutex, MOD_VOFA_TX_MUTEX_TIMEOUT_MS) == osOK);

        if (locked)
        {
            uint16_t pos = 0U;
            char num_buf[16];
            bool fmt_ok = true;

            if ((tag != NULL) && (tag[0] != '\0'))
                fmt_ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, tag) &&
                         vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ":");

            for (uint16_t i = 0U; fmt_ok && (i < n); i++)
            {
                if (i > 0U)
                    fmt_ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ",");
                if (fmt_ok)
                    fmt_ok = common_int_to_str(arr[i], num_buf, sizeof(num_buf)) &&
                             vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, num_buf);
            }

            if (fmt_ok)
                ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, "\n") &&
                     vofa_tx_submit(ctx, pos);

            if (ctx->bind.tx_mutex != NULL)
                (void)osMutexRelease(ctx->bind.tx_mutex);
        }
    }

    return ok;
}

/* 发送调试字符串并自动追加换行符 */
bool mod_vofa_send_string_ctx(mod_vofa_ctx_t *ctx, const char *str)
{
    bool ok = false;

    if (vofa_is_ready(ctx) && (str != NULL))
    {
        bool locked = (ctx->bind.tx_mutex == NULL) ||
                      (osMutexAcquire(ctx->bind.tx_mutex, MOD_VOFA_TX_MUTEX_TIMEOUT_MS) == osOK);

        if (locked)
        {
            uint16_t pos = 0U;

            ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, str) &&
                 vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, "\n") &&
                 vofa_tx_submit(ctx, pos);

            if (ctx->bind.tx_mutex != NULL)
                (void)osMutexRelease(ctx->bind.tx_mutex);
        }
    }

    return ok;
}
