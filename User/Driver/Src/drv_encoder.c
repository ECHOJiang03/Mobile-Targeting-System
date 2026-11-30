/**
 * @file    drv_encoder.c
 * @brief   正交编码器底层驱动封装（支持 16/32 位计数器与软件方向修正）
 */
#include "drv_encoder.h"

/* 校验计数器位宽配置 */
static bool drv_encoder_is_valid_counter_bits(uint8_t counter_bits)
{
    return (counter_bits == DRV_ENCODER_BITS_16) || (counter_bits == DRV_ENCODER_BITS_32);
}

/* 判断编码器上下文是否已初始化 */
static bool drv_encoder_is_ctx_inited(const drv_encoder_ctx_t *ctx)
{
    return (ctx != NULL) && (ctx->htim != NULL) &&
           drv_encoder_is_valid_counter_bits(ctx->counter_bits) &&
           ((ctx->direction == 1) || (ctx->direction == -1));
}

/* 初始化编码器上下文并清零硬件计数器 */
drv_encoder_status_e drv_encoder_ctx_init(drv_encoder_ctx_t *ctx,
                                          TIM_HandleTypeDef *htim,
                                          uint8_t counter_bits,
                                          bool invert)
{
    drv_encoder_status_e ret = DRV_ENCODER_STATUS_INVALID_PARAM;

    if ((ctx != NULL) && (htim != NULL) && drv_encoder_is_valid_counter_bits(counter_bits))
    {
        ctx->htim = htim;
        ctx->counter_bits = counter_bits;
        ctx->direction = invert ? -1 : 1;
        ctx->delta_last = 0;
        ctx->started = false;
        __HAL_TIM_SET_COUNTER(ctx->htim, 0U);
        ret = DRV_ENCODER_STATUS_OK;
    }

    return ret;
}

/* 启动编码器计数 */
drv_encoder_status_e drv_encoder_start(drv_encoder_ctx_t *ctx)
{
    drv_encoder_status_e ret = DRV_ENCODER_STATUS_INVALID_PARAM;

    if (ctx != NULL)
    {
        if (!drv_encoder_is_ctx_inited(ctx))
            ret = DRV_ENCODER_STATUS_INVALID_STATE;
        else if (ctx->started)
            ret = DRV_ENCODER_STATUS_OK;
        else if (HAL_TIM_Encoder_Start(ctx->htim, TIM_CHANNEL_ALL) == HAL_OK)
        {
            __HAL_TIM_SET_COUNTER(ctx->htim, 0U);
            ctx->delta_last = 0;
            ctx->started = true;
            ret = DRV_ENCODER_STATUS_OK;
        }
        else
        {
            ctx->started = false;
            ret = DRV_ENCODER_STATUS_HAL_FAIL;
        }
    }

    return ret;
}

/* 停止编码器计数并清零计数器 */
drv_encoder_status_e drv_encoder_stop(drv_encoder_ctx_t *ctx)
{
    drv_encoder_status_e ret = DRV_ENCODER_STATUS_INVALID_PARAM;

    if (ctx != NULL)
    {
        if (!drv_encoder_is_ctx_inited(ctx))
            ret = DRV_ENCODER_STATUS_INVALID_STATE;
        else if (!ctx->started)
            ret = DRV_ENCODER_STATUS_OK;
        else if (HAL_TIM_Encoder_Stop(ctx->htim, TIM_CHANNEL_ALL) == HAL_OK)
        {
            ctx->started = false;
            ctx->delta_last = 0;
            __HAL_TIM_SET_COUNTER(ctx->htim, 0U);
            ret = DRV_ENCODER_STATUS_OK;
        }
        else
            ret = DRV_ENCODER_STATUS_HAL_FAIL;
    }

    return ret;
}

/* 清零编码器硬件计数器 */
drv_encoder_status_e drv_encoder_reset(drv_encoder_ctx_t *ctx)
{
    drv_encoder_status_e ret = DRV_ENCODER_STATUS_INVALID_PARAM;

    if (ctx != NULL)
    {
        if (!drv_encoder_is_ctx_inited(ctx))
            ret = DRV_ENCODER_STATUS_INVALID_STATE;
        else
        {
            __HAL_TIM_SET_COUNTER(ctx->htim, 0U);
            ctx->delta_last = 0;
            ret = DRV_ENCODER_STATUS_OK;
        }
    }

    return ret;
}

/* 读取并清零自上次采样以来的有符号增量计数 */
drv_encoder_status_e drv_encoder_get_delta(drv_encoder_ctx_t *ctx, int32_t *delta_out)
{
    drv_encoder_status_e ret = DRV_ENCODER_STATUS_INVALID_PARAM;

    if ((ctx != NULL) && (delta_out != NULL))
    {
        if (!drv_encoder_is_ctx_inited(ctx) || !ctx->started)
            ret = DRV_ENCODER_STATUS_INVALID_STATE;
        else
        {
            int32_t raw = (ctx->counter_bits == DRV_ENCODER_BITS_16)
                              ? (int32_t)((int16_t)__HAL_TIM_GET_COUNTER(ctx->htim))
                              : (int32_t)__HAL_TIM_GET_COUNTER(ctx->htim);
            int32_t signed_delta = raw * (int32_t)ctx->direction;

            __HAL_TIM_SET_COUNTER(ctx->htim, 0U);
            *delta_out = signed_delta;
            ctx->delta_last = signed_delta;
            ret = DRV_ENCODER_STATUS_OK;
        }
    }

    return ret;
}

/* 查询编码器是否已启动 */
bool drv_encoder_is_started(const drv_encoder_ctx_t *ctx)
{
    return drv_encoder_is_ctx_inited(ctx) && ctx->started;
}
