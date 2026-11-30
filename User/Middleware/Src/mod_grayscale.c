/**
 * @file    mod_sensor.c
 * @author  姜凯中
 * @version v1.00
 * @date    2026-03-24
 * @brief   循迹传感器模块实现（ctx 架构）。
 * @details
 * 1. 文件作用：实现传感器上下文生命周期、映射绑定、状态采样和权重计算。
 * 2. 解耦边界：仅处理采样与语义转换，不处理任务调度和控制策略。
 * 3. 下层依赖：通过 `drv_gpio` 完成输入电平采样。
 */

#include "mod_grayscale.h"

#include <string.h>

static mod_sensor_ctx_t s_default_ctx;

/**
 * @brief 判断上下文是否可用于采样。
 * @param ctx 目标上下文。
 * @return true 可用。
 * @return false 不可用。
 */
static bool mod_sensor_ctx_ready(const mod_sensor_ctx_t *ctx)
{
    return ((ctx != NULL) && ctx->inited && ctx->bound);
}

/**
 * @brief 校验单个映射项。
 * @param item 映射项指针。
 * @return true 合法。
 * @return false 非法。
 */
static bool mod_sensor_check_item(const mod_sensor_map_item_t *item)
{
    if ((item == NULL) || (item->port == NULL))
    {
        return false;
    }

    if ((item->line_level != GPIO_LEVEL_LOW) && (item->line_level != GPIO_LEVEL_HIGH))
    {
        return false;
    }

    return true;
}

/**
 * @brief 执行一次全通道采样并更新缓存。
 * @param ctx 目标上下文。
 */
static void mod_sensor_sample(mod_sensor_ctx_t *ctx)
{
    uint8_t sampled_states[MOD_SENSOR_CHANNEL_NUM];
    float sum_weight = 0.0f;

    memset(sampled_states, 0, sizeof(sampled_states));

    for (uint8_t i = 0U; i < MOD_SENSOR_CHANNEL_NUM; i++)
    {
        const mod_sensor_map_item_t *item = &ctx->map[i];
        gpio_level_e level = drv_gpio_read(item->port, item->pin);

        if (level == item->line_level)
        {
            sampled_states[i] = 1U;
            sum_weight += item->factor;
        }
    }

    if (sum_weight > 1.0f)
    {
        sum_weight = 1.0f;
    }
    else if (sum_weight < -1.0f)
    {
        sum_weight = -1.0f;
    }

    memcpy(ctx->states, sampled_states, sizeof(ctx->states));
    ctx->weight = sum_weight;
}

mod_sensor_ctx_t *mod_sensor_get_default_ctx(void)
{
    return &s_default_ctx;
}

bool mod_sensor_ctx_init(mod_sensor_ctx_t *ctx, const mod_sensor_bind_t *bind)
{
    if (ctx == NULL)
    {
        return false;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->inited = true;

    if (bind != NULL)
    {
        return mod_sensor_bind(ctx, bind);
    }

    return true;
}

void mod_sensor_ctx_deinit(mod_sensor_ctx_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }

    mod_sensor_unbind(ctx);
    memset(ctx, 0, sizeof(*ctx));
}

bool mod_sensor_bind(mod_sensor_ctx_t *ctx, const mod_sensor_bind_t *bind)
{
    if ((ctx == NULL) || (!ctx->inited) || (bind == NULL) || (bind->map == NULL) ||
        (bind->map_num != MOD_SENSOR_CHANNEL_NUM))
    {
        return false;
    }

    for (uint8_t i = 0U; i < MOD_SENSOR_CHANNEL_NUM; i++)
    {
        if (!mod_sensor_check_item(&bind->map[i]))
        {
            return false;
        }
    }

    memcpy(ctx->map, bind->map, sizeof(ctx->map));
    ctx->bound = true;

    mod_sensor_init(ctx);
    return true;
}

void mod_sensor_unbind(mod_sensor_ctx_t *ctx)
{
    if ((ctx == NULL) || (!ctx->inited))
    {
        return;
    }

    memset(ctx->map, 0, sizeof(ctx->map));
    memset(ctx->states, 0, sizeof(ctx->states));
    ctx->weight = 0.0f;
    ctx->bound = false;
}

bool mod_sensor_is_bound(const mod_sensor_ctx_t *ctx)
{
    return mod_sensor_ctx_ready(ctx);
}

void mod_sensor_init(mod_sensor_ctx_t *ctx)
{
    if ((ctx == NULL) || (!ctx->inited))
    {
        return;
    }

    memset(ctx->states, 0, sizeof(ctx->states));
    ctx->weight = 0.0f;
}

bool mod_sensor_get_states(mod_sensor_ctx_t *ctx, uint8_t *states, uint8_t states_num)
{
    if (!mod_sensor_ctx_ready(ctx) || (states == NULL) || (states_num < MOD_SENSOR_CHANNEL_NUM))
    {
        return false;
    }

    mod_sensor_sample(ctx);
    memcpy(states, ctx->states, MOD_SENSOR_CHANNEL_NUM);

    return true;
}

float mod_sensor_get_weight(mod_sensor_ctx_t *ctx)
{
    if (!mod_sensor_ctx_ready(ctx))
    {
        return 0.0f;
    }

    mod_sensor_sample(ctx);
    return ctx->weight;
}
