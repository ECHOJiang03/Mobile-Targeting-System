/**
 * @file    mod_vofa.c
 * @brief   VOFA 串口调试协议模块实现
 */
#include "mod_vofa.h"
#include "mod_uart_guard.h"
#include "common_str.h"
#include "rtos_critical.h"
#include <string.h>

typedef struct
{
    const char *text;
    vofa_cmd_id_t cmd;
} vofa_cmd_entry_t;

static mod_vofa_ctx_t s_default_ctx;

static const vofa_cmd_entry_t s_cmd_table[] = {
    {"start", VOFA_CMD_START},
    {"stop",  VOFA_CMD_STOP}
};

static bool vofa_is_ready(const mod_vofa_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound && (ctx->bind.huart != NULL);
}

static bool vofa_append_str(char *dst, uint16_t cap, uint16_t *pos, const char *src)
{
    size_t len = strlen(src);
    if ((*pos + len + 1U) > cap)
    {
        return false;
    }
    memcpy(&dst[*pos], src, len);
    *pos = (uint16_t)(*pos + len);
    dst[*pos] = '\0';
    return true;
}

static bool vofa_tx_submit(mod_vofa_ctx_t *ctx, uint16_t len)
{
    bool ok;

    if (!vofa_is_ready(ctx) || (len == 0U))
    {
        return false;
    }

    ok = (drv_uart_send_dma_ex(ctx->bind.huart, (const uint8_t *)ctx->tx_buf, len) == DRV_UART_OK);
    return ok;
}

static void vofa_rx_isr_cb(UART_HandleTypeDef *huart,
                           drv_uart_rx_event_t event,
                           const uint8_t *data,
                           uint16_t len,
                           void *user_ctx)
{
    mod_vofa_ctx_t *ctx = (mod_vofa_ctx_t *)user_ctx;
    char rx_str[MOD_VOFA_RX_BUF_SIZE];
    uint16_t copy_len;

    if (!vofa_is_ready(ctx) || (ctx->bind.huart != huart) || (event == DRV_UART_RX_EVENT_HT))
    {
        return;
    }

    if ((data != NULL) && (len > 0U))
    {
        copy_len = (len >= sizeof(rx_str)) ? (uint16_t)(sizeof(rx_str) - 1U) : len;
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

mod_vofa_ctx_t *mod_vofa_get_default_ctx(void)
{
    return &s_default_ctx;
}

bool mod_vofa_ctx_init(mod_vofa_ctx_t *ctx, const mod_vofa_bind_t *bind)
{
    if (ctx == NULL)
    {
        return false;
    }

    if (ctx->inited && ctx->bound)
    {
        mod_vofa_unbind(ctx);
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->inited = true;
    return (bind != NULL) ? mod_vofa_bind(ctx, bind) : true;
}

bool mod_vofa_bind(mod_vofa_ctx_t *ctx, const mod_vofa_bind_t *bind)
{
    if ((ctx == NULL) || !ctx->inited || (bind == NULL) || (bind->huart == NULL))
    {
        return false;
    }

    if (ctx->bound)
    {
        mod_vofa_unbind(ctx);
    }

    if (!mod_uart_guard_claim(bind->huart, MOD_UART_OWNER_VOFA, ctx))
    {
        return false;
    }

    ctx->bind = *bind;
    ctx->last_cmd = VOFA_CMD_NONE;

    if (drv_uart_register_rx_callback(ctx->bind.huart, vofa_rx_isr_cb, ctx) != DRV_UART_OK)
    {
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_VOFA, ctx);
        return false;
    }

    (void)drv_uart_disable_rx_dma_half_transfer_irq(ctx->bind.huart);
    if (drv_uart_receive_dma_restart_ex(ctx->bind.huart, ctx->rx_buf, MOD_VOFA_RX_BUF_SIZE) != DRV_UART_OK)
    {
        (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_VOFA, ctx);
        return false;
    }

    ctx->bound = true;
    return true;
}

void mod_vofa_unbind(mod_vofa_ctx_t *ctx)
{
    if (!vofa_is_ready(ctx))
    {
        return;
    }

    (void)drv_uart_receive_dma_stop_ex(ctx->bind.huart);
    (void)drv_uart_unregister_rx_callback(ctx->bind.huart);
    (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_VOFA, ctx);
    ctx->bound = false;
}

bool mod_vofa_is_bound(const mod_vofa_ctx_t *ctx)
{
    return vofa_is_ready(ctx);
}

vofa_cmd_id_t mod_vofa_get_command_ctx(mod_vofa_ctx_t *ctx)
{
    rtos_crit_state_t crit;
    vofa_cmd_id_t cmd;

    if (!vofa_is_ready(ctx))
    {
        return VOFA_CMD_NONE;
    }

    crit = rtos_critical_enter();
    cmd = ctx->last_cmd;
    ctx->last_cmd = VOFA_CMD_NONE;
    rtos_critical_exit(crit);
    return cmd;
}

bool mod_vofa_send_float_ctx(mod_vofa_ctx_t *ctx, const char *tag, const float *arr, uint16_t n)
{
    uint16_t pos = 0U;
    char num_buf[24];
    bool ok = true;

    if (!vofa_is_ready(ctx) || (arr == NULL) || (n == 0U))
    {
        return false;
    }

    if ((ctx->bind.tx_mutex != NULL) &&
        (osMutexAcquire(ctx->bind.tx_mutex, MOD_VOFA_TX_MUTEX_TIMEOUT_MS) != osOK))
    {
        return false;
    }

    if ((tag != NULL) && (tag[0] != '\0'))
    {
        ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, tag) &&
             vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ":");
    }

    for (uint16_t i = 0U; ok && (i < n); i++)
    {
        if (i > 0U)
        {
            ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ",");
        }
        if (ok)
        {
            ok = common_float_to_str(arr[i], num_buf, sizeof(num_buf)) &&
                 vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, num_buf);
        }
    }

    if (ok)
    {
        ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, "\n") &&
             vofa_tx_submit(ctx, pos);
    }

    if (ctx->bind.tx_mutex != NULL)
    {
        (void)osMutexRelease(ctx->bind.tx_mutex);
    }
    return ok;
}

bool mod_vofa_send_int_ctx(mod_vofa_ctx_t *ctx, const char *tag, const int32_t *arr, uint16_t n)
{
    uint16_t pos = 0U;
    char num_buf[16];
    bool ok = true;

    if (!vofa_is_ready(ctx) || (arr == NULL) || (n == 0U))
    {
        return false;
    }

    if ((ctx->bind.tx_mutex != NULL) &&
        (osMutexAcquire(ctx->bind.tx_mutex, MOD_VOFA_TX_MUTEX_TIMEOUT_MS) != osOK))
    {
        return false;
    }

    if ((tag != NULL) && (tag[0] != '\0'))
    {
        ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, tag) &&
             vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ":");
    }

    for (uint16_t i = 0U; ok && (i < n); i++)
    {
        if (i > 0U)
        {
            ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, ",");
        }
        if (ok)
        {
            ok = common_int_to_str(arr[i], num_buf, sizeof(num_buf)) &&
                 vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, num_buf);
        }
    }

    if (ok)
    {
        ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, "\n") &&
             vofa_tx_submit(ctx, pos);
    }

    if (ctx->bind.tx_mutex != NULL)
    {
        (void)osMutexRelease(ctx->bind.tx_mutex);
    }
    return ok;
}

bool mod_vofa_send_string_ctx(mod_vofa_ctx_t *ctx, const char *str)
{
    uint16_t pos = 0U;
    bool ok;

    if (!vofa_is_ready(ctx) || (str == NULL))
    {
        return false;
    }

    if ((ctx->bind.tx_mutex != NULL) &&
        (osMutexAcquire(ctx->bind.tx_mutex, MOD_VOFA_TX_MUTEX_TIMEOUT_MS) != osOK))
    {
        return false;
    }

    ok = vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, str) &&
         vofa_append_str(ctx->tx_buf, MOD_VOFA_TX_BUF_SIZE, &pos, "\n") &&
         vofa_tx_submit(ctx, pos);

    if (ctx->bind.tx_mutex != NULL)
    {
        (void)osMutexRelease(ctx->bind.tx_mutex);
    }
    return ok;
}
