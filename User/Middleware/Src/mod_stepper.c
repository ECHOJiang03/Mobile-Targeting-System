/**
 * @file    mod_stepper.c
 * @brief   闭环步进电机串口协议模块实现（EMM V5 TX-Only）
 */
#include "mod_stepper.h"
#include "mod_uart_guard.h"
#include <string.h>

/* 判断步进协议上下文是否已绑定串口与驱动地址 */
static bool stepper_is_ready(const mod_stepper_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound &&
           (ctx->bind.huart != NULL) && (ctx->bind.driver_addr != 0U);
}

/* 轮询刷新 DMA 发送完成状态，超时则强制中止恢复 */
static void stepper_refresh_tx(mod_stepper_ctx_t *ctx)
{
    if (stepper_is_ready(ctx) && ctx->tx_active)
    {
        if (drv_uart_is_tx_free(ctx->bind.huart))
        {
            ctx->tx_active = false;
            ctx->tx_ok_count++;
        }
        else if ((uint32_t)(osKernelGetTickCount() - ctx->tx_active_tick) >= MOD_STEPPER_TX_ACTIVE_TIMEOUT_MS)
        {
            (void)HAL_UART_AbortTransmit(ctx->bind.huart);
            ctx->tx_active = false;
            ctx->tx_fail_count++;
        }
    }
}

/* 带互斥锁与忙检测的协议帧 DMA 发送入口 */
static bool stepper_send_frame(mod_stepper_ctx_t *ctx, const uint8_t *frame, uint16_t len)
{
    bool ok = false;

    if (stepper_is_ready(ctx) && (frame != NULL) && (len > 0U) && (len <= MOD_STEPPER_TX_BUF_SIZE))
    {
        stepper_refresh_tx(ctx);
        if (ctx->tx_active)
            ctx->tx_fail_count++;
        else
        {
            bool locked = (ctx->bind.tx_mutex == NULL) ||
                          (osMutexAcquire(ctx->bind.tx_mutex, MOD_STEPPER_TX_MUTEX_TIMEOUT_MS) == osOK);

            if (!locked)
                ctx->tx_fail_count++;
            else
            {
                memcpy(ctx->tx_buf, frame, len);
                if (drv_uart_send_dma_ex(ctx->bind.huart, ctx->tx_buf, len) == DRV_UART_OK)
                {
                    ctx->tx_active = true;
                    ctx->tx_active_tick = osKernelGetTickCount();
                    ok = true;
                }
                else
                    ctx->tx_fail_count++;

                if (ctx->bind.tx_mutex != NULL)
                    (void)osMutexRelease(ctx->bind.tx_mutex);
            }
        }
    }

    return ok;
}

/* 初始化步进协议上下文，可选立即绑定串口 */
bool mod_stepper_ctx_init(mod_stepper_ctx_t *ctx, const mod_stepper_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        if (ctx->inited && ctx->bound)
            mod_stepper_unbind(ctx);

        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_stepper_bind(ctx, bind) : true;
    }

    return ret;
}

/* 绑定步进驱动串口与设备地址 */
bool mod_stepper_bind(mod_stepper_ctx_t *ctx, const mod_stepper_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) &&
        (bind->huart != NULL) && (bind->driver_addr != 0U))
    {
        if (ctx->bound)
            mod_stepper_unbind(ctx);

        if (mod_uart_guard_claim(bind->huart, MOD_UART_OWNER_STEPPER, ctx))
        {
            ctx->bind = *bind;
            ctx->tx_active = false;
            ctx->bound = true;
            ret = true;
        }
    }

    return ret;
}

/* 解除步进串口绑定并释放端口归属权 */
void mod_stepper_unbind(mod_stepper_ctx_t *ctx)
{
    if (stepper_is_ready(ctx))
    {
        (void)mod_uart_guard_release(ctx->bind.huart, MOD_UART_OWNER_STEPPER, ctx);
        ctx->tx_active = false;
        ctx->bound = false;
    }
}

/* 查询步进协议通道是否已就绪 */
bool mod_stepper_is_bound(const mod_stepper_ctx_t *ctx)
{
    return stepper_is_ready(ctx);
}

/* 周期推进发送完成与超时检测 */
void mod_stepper_process(mod_stepper_ctx_t *ctx)
{
    stepper_refresh_tx(ctx);
}

/* 发送原始自定义协议帧 */
bool mod_stepper_send_raw(mod_stepper_ctx_t *ctx, const uint8_t *buf, uint16_t len)
{
    return stepper_send_frame(ctx, buf, len);
}

/* 发送驱动使能/失能命令（0xF3 0xAB） */
bool mod_stepper_enable(mod_stepper_ctx_t *ctx, bool enable, bool sync_flag)
{
    bool ok = false;

    if (stepper_is_ready(ctx))
    {
        uint8_t frame[6] = {
            ctx->bind.driver_addr, 0xF3U, 0xABU,
            (uint8_t)enable, (uint8_t)sync_flag, MOD_STEPPER_FRAME_TAIL
        };
        ok = stepper_send_frame(ctx, frame, sizeof(frame));
    }

    return ok;
}

/* 发送速度模式命令（0xF6，含转速限幅） */
bool mod_stepper_velocity(mod_stepper_ctx_t *ctx, mod_stepper_dir_e dir, uint16_t vel_rpm, uint8_t acc, bool sync_flag)
{
    bool ok = false;

    if (stepper_is_ready(ctx))
    {
        uint16_t rpm = (vel_rpm > MOD_STEPPER_VEL_MAX_RPM) ? MOD_STEPPER_VEL_MAX_RPM : vel_rpm;
        uint8_t frame[8] = {
            ctx->bind.driver_addr, 0xF6U, (uint8_t)dir,
            (uint8_t)(rpm >> 8U), (uint8_t)(rpm & 0xFFU),
            acc, (uint8_t)sync_flag, MOD_STEPPER_FRAME_TAIL
        };
        ok = stepper_send_frame(ctx, frame, sizeof(frame));
    }

    return ok;
}

/* 发送位置模式命令（0xFD，支持相对/绝对位置与转速限幅） */
bool mod_stepper_position(mod_stepper_ctx_t *ctx,
                          mod_stepper_dir_e dir,
                          uint16_t vel_rpm,
                          uint8_t acc,
                          uint32_t pulse,
                          bool absolute_mode,
                          bool sync_flag)
{
    bool ok = false;

    if (stepper_is_ready(ctx))
    {
        uint16_t rpm = (vel_rpm > MOD_STEPPER_VEL_MAX_RPM) ? MOD_STEPPER_VEL_MAX_RPM : vel_rpm;
        uint8_t frame[13] = {
            ctx->bind.driver_addr, 0xFDU, (uint8_t)dir,
            (uint8_t)(rpm >> 8U), (uint8_t)(rpm & 0xFFU), acc,
            (uint8_t)(pulse >> 24U), (uint8_t)(pulse >> 16U),
            (uint8_t)(pulse >> 8U),  (uint8_t)(pulse & 0xFFU),
            (uint8_t)absolute_mode, (uint8_t)sync_flag, MOD_STEPPER_FRAME_TAIL
        };
        ok = stepper_send_frame(ctx, frame, sizeof(frame));
    }

    return ok;
}

/* 发送立即停止命令（0xFE 0x98） */
bool mod_stepper_stop(mod_stepper_ctx_t *ctx, bool sync_flag)
{
    bool ok = false;

    if (stepper_is_ready(ctx))
    {
        uint8_t frame[5] = {
            ctx->bind.driver_addr, 0xFEU, 0x98U,
            (uint8_t)sync_flag, MOD_STEPPER_FRAME_TAIL
        };
        ok = stepper_send_frame(ctx, frame, sizeof(frame));
    }

    return ok;
}
