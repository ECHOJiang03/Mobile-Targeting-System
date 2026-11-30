/**
 * @file    mod_stepper.c
 * @brief   闭环步进电机串口协议模块实现（EMM V5 TX-Only）
 */
#include "mod_stepper.h"
#include "mod_uart_guard.h"
#include <string.h>

static bool stepper_is_ready(const mod_stepper_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound &&
           (ctx->bind.huart != NULL) && (ctx->bind.driver_addr != 0U);
}

static void stepper_refresh_tx(mod_stepper_ctx_t *ctx)
{
    if (!stepper_is_ready(ctx) || !ctx->tx_active)
    {
        return;
    }

    if (drv_uart_is_tx_free(ctx->bind.huart))
    {
        ctx->tx_active = false;
        ctx->tx_ok_count++;
    }
    else if ((uint32_t)(HAL_GetTick() - ctx->tx_active_tick) >= MOD_STEPPER_TX_ACTIVE_TIMEOUT_MS)
    {
        (void)HAL_UART_AbortTransmit(ctx->bind.huart);
        ctx->tx_active = false;
        ctx->tx_fail_count++;
    }
}

static bool stepper_send_frame(mod_stepper_ctx_t *ctx, const uint8_t *frame, uint16_t len)
{
    bool ok = false;

    if (!stepper_is_ready(ctx) || (frame == NULL) || (len == 0U) || (len > MOD_STEPPER_TX_BUF_SIZE))
    {
        return false;
    }

    stepper_refresh_tx(ctx);
    if (ctx->tx_active)
    {
        ctx->tx_fail_count++;
        return false;
    }

    if ((ctx->bind.tx_mutex != NULL) &&
        (osMutexAcquire(ctx->bind.tx_mutex, MOD_STEPPER_TX_MUTEX_TIMEOUT_MS) != osOK))
    {
        ctx->tx_fail_count++;
        return false;
    }

    memcpy(ctx->tx_buf, frame, len);
    if (drv_uart_send_dma_ex(ctx->bind.huart, ctx->tx_buf, len) == DRV_UART_OK)
    {
        ctx->tx_active = true;
        ctx->tx_active_tick = HAL_GetTick();
        ok = true;
    }
    else
    {
        ctx->tx_fail_count++;
    }

    if (ctx->bind.tx_mutex != NULL)
    {
        (void)osMutexRelease(ctx->bind.tx_mutex);
    }
    return ok;
}

bool mod_stepper_ctx_init(mod_stepper_ctx_t *ctx, const mod_stepper_bind_t *bind)
{
    if (ctx == NULL)
    {
        return false;
    }

    if (ctx->inited && ctx->bound)
    {
        mod_stepper_unbind(ctx);
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->inited = true;
    return (bind != NULL) ? mod_stepper_bind(ctx, bind) : true;
}

bool mod_stepper_bind(mod_stepper_ctx_t *ctx, const mod_stepper_bind_t *bind)
{
    if ((ctx == NULL) || !ctx->inited || (bind == NULL) ||
        (bind->huart == NULL) || (bind->driver_addr == 0U))
    {
        return false;
    }

    if (ctx->bound)
    {
        mod_stepper_unbind(ctx);
    }

    if (!mod_uart_guard_claim(bind->huart, MOD_UART_OWNER_STEPPER, ctx))
    {
        return false;
    }

    ctx->bind = *bind;
    ctx->tx_active = false;
    ctx->bound = true;
    return true;
}

void mod_stepper_unbind(mod_stepper_ctx_t *ctx)
{
    if (!stepper_is_ready(ctx))
    {
        return;
    }

    (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_STEPPER, ctx);
    ctx->tx_active = false;
    ctx->bound = false;
}

bool mod_stepper_is_bound(const mod_stepper_ctx_t *ctx)
{
    return stepper_is_ready(ctx);
}

void mod_stepper_process(mod_stepper_ctx_t *ctx)
{
    stepper_refresh_tx(ctx);
}

bool mod_stepper_send_raw(mod_stepper_ctx_t *ctx, const uint8_t *buf, uint16_t len)
{
    return stepper_send_frame(ctx, buf, len);
}

bool mod_stepper_enable(mod_stepper_ctx_t *ctx, bool enable, bool sync_flag)
{
    uint8_t frame[6];

    if (!stepper_is_ready(ctx))
    {
        return false;
    }

    frame[0] = ctx->bind.driver_addr;
    frame[1] = 0xF3U;
    frame[2] = 0xABU;
    frame[3] = (uint8_t)enable;
    frame[4] = (uint8_t)sync_flag;
    frame[5] = MOD_STEPPER_FRAME_TAIL;
    return stepper_send_frame(ctx, frame, sizeof(frame));
}

bool mod_stepper_velocity(mod_stepper_ctx_t *ctx, mod_stepper_dir_e dir, uint16_t vel_rpm, uint8_t acc, bool sync_flag)
{
    uint8_t frame[8];

    if (!stepper_is_ready(ctx))
    {
        return false;
    }

    if (vel_rpm > MOD_STEPPER_VEL_MAX_RPM)
    {
        vel_rpm = MOD_STEPPER_VEL_MAX_RPM;
    }

    frame[0] = ctx->bind.driver_addr;
    frame[1] = 0xF6U;
    frame[2] = (uint8_t)dir;
    frame[3] = (uint8_t)(vel_rpm >> 8U);
    frame[4] = (uint8_t)(vel_rpm & 0xFFU);
    frame[5] = acc;
    frame[6] = (uint8_t)sync_flag;
    frame[7] = MOD_STEPPER_FRAME_TAIL;
    return stepper_send_frame(ctx, frame, sizeof(frame));
}

bool mod_stepper_position(mod_stepper_ctx_t *ctx,
                          mod_stepper_dir_e dir,
                          uint16_t vel_rpm,
                          uint8_t acc,
                          uint32_t pulse,
                          bool absolute_mode,
                          bool sync_flag)
{
    uint8_t frame[13];

    if (!stepper_is_ready(ctx))
    {
        return false;
    }

    if (vel_rpm > MOD_STEPPER_VEL_MAX_RPM)
    {
        vel_rpm = MOD_STEPPER_VEL_MAX_RPM;
    }

    frame[0] = ctx->bind.driver_addr;
    frame[1] = 0xFDU;
    frame[2] = (uint8_t)dir;
    frame[3] = (uint8_t)(vel_rpm >> 8U);
    frame[4] = (uint8_t)(vel_rpm & 0xFFU);
    frame[5] = acc;
    frame[6] = (uint8_t)(pulse >> 24U);
    frame[7] = (uint8_t)(pulse >> 16U);
    frame[8] = (uint8_t)(pulse >> 8U);
    frame[9] = (uint8_t)(pulse & 0xFFU);
    frame[10] = (uint8_t)absolute_mode;
    frame[11] = (uint8_t)sync_flag;
    frame[12] = MOD_STEPPER_FRAME_TAIL;
    return stepper_send_frame(ctx, frame, sizeof(frame));
}

bool mod_stepper_stop(mod_stepper_ctx_t *ctx, bool sync_flag)
{
    uint8_t frame[5];

    if (!stepper_is_ready(ctx))
    {
        return false;
    }

    frame[0] = ctx->bind.driver_addr;
    frame[1] = 0xFEU;
    frame[2] = 0x98U;
    frame[3] = (uint8_t)sync_flag;
    frame[4] = MOD_STEPPER_FRAME_TAIL;
    return stepper_send_frame(ctx, frame, sizeof(frame));
}
