/**
 * @file    mod_relay.c
 * @brief   继电器模块实现（激光与蜂鸣器通道控制）
 */
#include "mod_relay.h"
#include <string.h>

static mod_relay_ctx_t s_default_ctx;

/* 校验继电器通道枚举是否合法 */
static bool mod_relay_is_valid_id(mod_relay_id_e relay)
{
    return (relay >= RELAY_LASER) && (relay < RELAY_MAX);
}

/* 取反逻辑电平 */
static gpio_level_e mod_relay_invert_level(gpio_level_e level)
{
    return (level == GPIO_LEVEL_LOW) ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW;
}

/* 判断继电器上下文是否已就绪 */
static bool mod_relay_ctx_ready(const mod_relay_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound;
}

/* 校验单个继电器引脚配置项 */
static bool mod_relay_check_item(const mod_relay_hw_cfg_t *item)
{
    return (item != NULL) && (item->port != NULL) &&
           ((item->active_level == GPIO_LEVEL_LOW) || (item->active_level == GPIO_LEVEL_HIGH));
}

/* 获取默认继电器上下文 */
mod_relay_ctx_t *mod_relay_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化继电器上下文，可选立即绑定引脚表 */
bool mod_relay_ctx_init(mod_relay_ctx_t *ctx, const mod_relay_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_relay_bind(ctx, bind) : true;
    }

    return ret;
}

/* 反初始化继电器上下文 */
void mod_relay_ctx_deinit(mod_relay_ctx_t *ctx)
{
    if (ctx != NULL)
    {
        mod_relay_unbind(ctx);
        memset(ctx, 0, sizeof(*ctx));
    }
}

/* 绑定继电器引脚映射表 */
bool mod_relay_bind(mod_relay_ctx_t *ctx, const mod_relay_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) && (bind->map != NULL) && (bind->map_num == RELAY_MAX))
    {
        bool valid = true;

        for (uint8_t i = 0U; valid && (i < RELAY_MAX); i++)
            if (!mod_relay_check_item(&bind->map[i]))
                valid = false;

        if (valid)
        {
            memcpy(ctx->map, bind->map, sizeof(ctx->map));
            ctx->bound = true;
            ret = true;
        }
    }

    return ret;
}

/* 解除继电器绑定 */
void mod_relay_unbind(mod_relay_ctx_t *ctx)
{
    if ((ctx != NULL) && ctx->inited)
    {
        memset(ctx->map, 0, sizeof(ctx->map));
        ctx->bound = false;
    }
}

/* 查询继电器模块是否已就绪 */
bool mod_relay_is_bound(const mod_relay_ctx_t *ctx)
{
    return mod_relay_ctx_ready(ctx);
}

/* 上电断开全部继电器确保安全态 */
void mod_relay_init(mod_relay_ctx_t *ctx)
{
    if (mod_relay_ctx_ready(ctx))
        for (uint8_t i = 0U; i < RELAY_MAX; i++)
            mod_relay_off(ctx, (mod_relay_id_e)i);
}

/* 吸合指定继电器 */
void mod_relay_on(mod_relay_ctx_t *ctx, mod_relay_id_e relay)
{
    if (mod_relay_ctx_ready(ctx) && mod_relay_is_valid_id(relay))
    {
        const mod_relay_hw_cfg_t *cfg = &ctx->map[(uint8_t)relay];
        drv_gpio_write(cfg->port, cfg->pin, cfg->active_level);
    }
}

/* 断开指定继电器 */
void mod_relay_off(mod_relay_ctx_t *ctx, mod_relay_id_e relay)
{
    if (mod_relay_ctx_ready(ctx) && mod_relay_is_valid_id(relay))
    {
        const mod_relay_hw_cfg_t *cfg = &ctx->map[(uint8_t)relay];
        drv_gpio_write(cfg->port, cfg->pin, mod_relay_invert_level(cfg->active_level));
    }
}

/* 翻转指定继电器状态 */
void mod_relay_toggle(mod_relay_ctx_t *ctx, mod_relay_id_e relay)
{
    if (mod_relay_ctx_ready(ctx) && mod_relay_is_valid_id(relay))
    {
        const mod_relay_hw_cfg_t *cfg = &ctx->map[(uint8_t)relay];
        drv_gpio_toggle(cfg->port, cfg->pin);
    }
}
