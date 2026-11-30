/**
 * @file    mod_battery.c
 * @brief   电池电压采样与分压换算模块实现
 */
#include "mod_battery.h"
#include "drv_adc.h"
#include <string.h>

static mod_battery_ctx_t s_default_ctx;

/* 判断电池模块上下文是否已就绪 */
static bool mod_battery_ctx_ready(const mod_battery_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound && (ctx->hadc != NULL);
}

/* 校验绑定参数有效性 */
static bool mod_battery_check_bind(const mod_battery_bind_t *bind)
{
    return (bind != NULL) && (bind->hadc != NULL) &&
           (bind->adc_ref_v > 0.0f) && (bind->adc_res > 0.0f) &&
           (bind->voltage_ratio > 0.0f) && (bind->sample_cnt > 0U);
}

/* 获取默认电池模块上下文 */
mod_battery_ctx_t *mod_battery_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化电池模块上下文，可选立即绑定参数 */
bool mod_battery_ctx_init(mod_battery_ctx_t *ctx, const mod_battery_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_battery_bind(ctx, bind) : true;
    }

    return ret;
}

/* 反初始化电池模块上下文 */
void mod_battery_ctx_deinit(mod_battery_ctx_t *ctx)
{
    if (ctx != NULL)
    {
        mod_battery_unbind(ctx);
        memset(ctx, 0, sizeof(*ctx));
    }
}

/* 绑定 ADC 句柄与电压换算参数 */
bool mod_battery_bind(mod_battery_ctx_t *ctx, const mod_battery_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && mod_battery_check_bind(bind))
    {
        ctx->hadc = bind->hadc;
        ctx->adc_ref_v = bind->adc_ref_v;
        ctx->adc_res = bind->adc_res;
        ctx->voltage_ratio = bind->voltage_ratio;
        ctx->sample_cnt = bind->sample_cnt;
        ctx->bound = true;
        ret = true;
    }

    return ret;
}

/* 解除电池模块绑定 */
void mod_battery_unbind(mod_battery_ctx_t *ctx)
{
    if ((ctx != NULL) && ctx->inited)
    {
        ctx->hadc = NULL;
        ctx->adc_ref_v = 0.0f;
        ctx->adc_res = 0.0f;
        ctx->voltage_ratio = 0.0f;
        ctx->sample_cnt = 0U;
        ctx->bound = false;
    }
}

/* 查询电池模块是否已就绪 */
bool mod_battery_is_bound(const mod_battery_ctx_t *ctx)
{
    return mod_battery_ctx_ready(ctx);
}

/* 执行一次均值 ADC 采样并更新缓存电压 */
bool mod_battery_update(mod_battery_ctx_t *ctx)
{
    bool ok = false;

    if (mod_battery_ctx_ready(ctx))
    {
        uint16_t raw_avg = 0U;
        if (drv_adc_read_raw_avg(ctx->hadc, ctx->sample_cnt, &raw_avg))
        {
            float pin_v = ((float)raw_avg / ctx->adc_res) * ctx->adc_ref_v;
            ctx->cached_voltage = pin_v * ctx->voltage_ratio;
            ok = true;
        }
    }

    return ok;
}

/* 读取最近一次缓存的电池电压（单位：V） */
float mod_battery_get_voltage(const mod_battery_ctx_t *ctx)
{
    return (ctx != NULL) ? ctx->cached_voltage : 0.0f;
}
