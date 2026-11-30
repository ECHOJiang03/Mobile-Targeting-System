/**
 * @file    mod_grayscale.c
 * @brief   12 路灰度循迹传感器模块实现（状态采样与加权偏航误差计算）
 */
#include "mod_grayscale.h"
#include <string.h>

static mod_grayscale_ctx_t s_default_ctx;

/* 判断灰度模块上下文是否已就绪 */
static bool mod_grayscale_ctx_ready(const mod_grayscale_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound;
}

/* 校验单路灰度通道配置项 */
static bool mod_grayscale_check_item(const mod_grayscale_map_item_t *item)
{
    return (item != NULL) && (item->port != NULL) &&
           ((item->line_level == GPIO_LEVEL_LOW) || (item->line_level == GPIO_LEVEL_HIGH));
}

/* 执行一次 12 路全通道采样并计算归一化权重 */
static void mod_grayscale_sample(mod_grayscale_ctx_t *ctx)
{
    uint8_t sampled_states[MOD_GRAYSCALE_CHANNEL_NUM] = {0};
    float sum_weight = 0.0f;

    for (uint8_t i = 0U; i < MOD_GRAYSCALE_CHANNEL_NUM; i++)
    {
        const mod_grayscale_map_item_t *item = &ctx->map[i];
        if (drv_gpio_read(item->port, item->pin) == item->line_level)
        {
            sampled_states[i] = 1U;
            sum_weight += item->factor;
        }
    }

    if (sum_weight > 1.0f)
        sum_weight = 1.0f;
    else if (sum_weight < -1.0f)
        sum_weight = -1.0f;

    memcpy(ctx->states, sampled_states, sizeof(ctx->states));
    ctx->weight = sum_weight;
}

/* 获取默认灰度模块上下文 */
mod_grayscale_ctx_t *mod_grayscale_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化灰度模块上下文，可选立即绑定引脚表 */
bool mod_grayscale_ctx_init(mod_grayscale_ctx_t *ctx, const mod_grayscale_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_grayscale_bind(ctx, bind) : true;
    }

    return ret;
}

/* 反初始化灰度模块上下文 */
void mod_grayscale_ctx_deinit(mod_grayscale_ctx_t *ctx)
{
    if (ctx != NULL)
    {
        mod_grayscale_unbind(ctx);
        memset(ctx, 0, sizeof(*ctx));
    }
}

/* 绑定 12 路灰度引脚与权重映射表 */
bool mod_grayscale_bind(mod_grayscale_ctx_t *ctx, const mod_grayscale_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) &&
        (bind->map != NULL) && (bind->map_num == MOD_GRAYSCALE_CHANNEL_NUM))
    {
        bool valid = true;

        for (uint8_t i = 0U; valid && (i < MOD_GRAYSCALE_CHANNEL_NUM); i++)
            if (!mod_grayscale_check_item(&bind->map[i]))
                valid = false;

        if (valid)
        {
            memcpy(ctx->map, bind->map, sizeof(ctx->map));
            ctx->bound = true;
            mod_grayscale_init(ctx);
            ret = true;
        }
    }

    return ret;
}

/* 解除灰度模块绑定 */
void mod_grayscale_unbind(mod_grayscale_ctx_t *ctx)
{
    if ((ctx != NULL) && ctx->inited)
    {
        memset(ctx->map, 0, sizeof(ctx->map));
        memset(ctx->states, 0, sizeof(ctx->states));
        ctx->weight = 0.0f;
        ctx->bound = false;
    }
}

/* 查询灰度模块是否已就绪 */
bool mod_grayscale_is_bound(const mod_grayscale_ctx_t *ctx)
{
    return mod_grayscale_ctx_ready(ctx);
}

/* 清零灰度采样缓存与权重 */
void mod_grayscale_init(mod_grayscale_ctx_t *ctx)
{
    if ((ctx != NULL) && ctx->inited)
    {
        memset(ctx->states, 0, sizeof(ctx->states));
        ctx->weight = 0.0f;
    }
}

/* 采样并输出 12 路黑线触发状态数组 */
bool mod_grayscale_get_states(mod_grayscale_ctx_t *ctx, uint8_t *states, uint8_t states_num)
{
    bool ret = false;

    if (mod_grayscale_ctx_ready(ctx) && (states != NULL) && (states_num >= MOD_GRAYSCALE_CHANNEL_NUM))
    {
        mod_grayscale_sample(ctx);
        memcpy(states, ctx->states, MOD_GRAYSCALE_CHANNEL_NUM);
        ret = true;
    }

    return ret;
}

/* 采样并返回归一化加权偏航误差 [-1.0, 1.0] */
float mod_grayscale_get_weight(mod_grayscale_ctx_t *ctx)
{
    float weight = 0.0f;

    if (mod_grayscale_ctx_ready(ctx))
    {
        mod_grayscale_sample(ctx);
        weight = ctx->weight;
    }

    return weight;
}
