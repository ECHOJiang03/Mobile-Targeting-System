/**
 * @file    drv_pwm.c
 * @brief   PWM 底层驱动封装（通道校验、幂等启停与占空比反相限幅）
 */
#include "drv_pwm.h"

/* 校验 TIM 通道号是否有效 */
static bool drv_pwm_is_valid_channel(uint32_t channel)
{
    return (channel == TIM_CHANNEL_1) || (channel == TIM_CHANNEL_2) ||
           (channel == TIM_CHANNEL_3) || (channel == TIM_CHANNEL_4);
}

/* 判断 PWM 上下文是否已初始化 */
static bool drv_pwm_is_ctx_inited(const drv_pwm_ctx_t *ctx)
{
    return (ctx != NULL) && (ctx->htim != NULL) && (ctx->duty_max > 0U) &&
           drv_pwm_is_valid_channel(ctx->channel);
}

/* 初始化 PWM 上下文并将初始占空比清零 */
drv_pwm_status_e drv_pwm_ctx_init(drv_pwm_ctx_t *ctx,
                                  TIM_HandleTypeDef *htim,
                                  uint32_t channel,
                                  uint16_t duty_max,
                                  bool invert)
{
    drv_pwm_status_e ret = DRV_PWM_STATUS_INVALID_PARAM;

    if ((ctx != NULL) && (htim != NULL) && (duty_max > 0U) && drv_pwm_is_valid_channel(channel))
    {
        ctx->htim = htim;
        ctx->channel = channel;
        ctx->duty_max = duty_max;
        ctx->duty_last = 0U;
        ctx->invert = invert;
        ctx->started = false;
        __HAL_TIM_SET_COMPARE(ctx->htim, ctx->channel, 0U);
        ret = DRV_PWM_STATUS_OK;
    }

    return ret;
}

/* 启动 PWM 输出（幂等） */
drv_pwm_status_e drv_pwm_start(drv_pwm_ctx_t *ctx)
{
    drv_pwm_status_e ret = DRV_PWM_STATUS_INVALID_PARAM;

    if (ctx != NULL)
    {
        if (!drv_pwm_is_ctx_inited(ctx))
            ret = DRV_PWM_STATUS_INVALID_STATE;
        else if (ctx->started)
            ret = DRV_PWM_STATUS_OK;
        else
        {
            __HAL_TIM_SET_COMPARE(ctx->htim, ctx->channel, 0U);
            ctx->duty_last = 0U;

            if (HAL_TIM_PWM_Start(ctx->htim, ctx->channel) == HAL_OK)
            {
                ctx->started = true;
                ret = DRV_PWM_STATUS_OK;
            }
            else
            {
                ctx->started = false;
                ret = DRV_PWM_STATUS_HAL_FAIL;
            }
        }
    }

    return ret;
}

/* 停止 PWM 输出并清零比较寄存器（幂等） */
drv_pwm_status_e drv_pwm_stop(drv_pwm_ctx_t *ctx)
{
    drv_pwm_status_e ret = DRV_PWM_STATUS_INVALID_PARAM;

    if (ctx != NULL)
    {
        if (!drv_pwm_is_ctx_inited(ctx))
            ret = DRV_PWM_STATUS_INVALID_STATE;
        else if (!ctx->started)
        {
            __HAL_TIM_SET_COMPARE(ctx->htim, ctx->channel, 0U);
            ctx->duty_last = 0U;
            ret = DRV_PWM_STATUS_OK;
        }
        else if (HAL_TIM_PWM_Stop(ctx->htim, ctx->channel) == HAL_OK)
        {
            __HAL_TIM_SET_COMPARE(ctx->htim, ctx->channel, 0U);
            ctx->duty_last = 0U;
            ctx->started = false;
            ret = DRV_PWM_STATUS_OK;
        }
        else
            ret = DRV_PWM_STATUS_HAL_FAIL;
    }

    return ret;
}

/* 写入 PWM 占空比（自动限幅与可选反相） */
drv_pwm_status_e drv_pwm_set_duty(drv_pwm_ctx_t *ctx, uint16_t duty)
{
    drv_pwm_status_e ret = DRV_PWM_STATUS_INVALID_PARAM;

    if (ctx != NULL)
    {
        if (!drv_pwm_is_ctx_inited(ctx) || !ctx->started)
            ret = DRV_PWM_STATUS_INVALID_STATE;
        else
        {
            uint16_t limited = (duty > ctx->duty_max) ? ctx->duty_max : duty;
            uint16_t output = ctx->invert ? (uint16_t)(ctx->duty_max - limited) : limited;

            __HAL_TIM_SET_COMPARE(ctx->htim, ctx->channel, output);
            ctx->duty_last = output;
            ret = DRV_PWM_STATUS_OK;
        }
    }

    return ret;
}

/* 获取占空比上限 */
uint16_t drv_pwm_get_duty_max(const drv_pwm_ctx_t *ctx)
{
    return drv_pwm_is_ctx_inited(ctx) ? ctx->duty_max : 0U;
}

/* 查询 PWM 通道是否已启动 */
bool drv_pwm_is_started(const drv_pwm_ctx_t *ctx)
{
    return drv_pwm_is_ctx_inited(ctx) && ctx->started;
}
