/**
 * @file    mod_led.c
 * @brief   指示灯模块实现（逻辑通道映射与极性封装）
 */
#include "mod_led.h"
#include <string.h>

static mod_led_ctx_t s_default_ctx;

/* 校验 LED 通道枚举是否合法 */
static bool mod_led_is_valid_id(mod_led_id_e led)
{
    return (led >= LED_RED) && (led < LED_MAX);
}

/* 取反逻辑电平 */
static gpio_level_e mod_led_invert_level(gpio_level_e level)
{
    return (level == GPIO_LEVEL_LOW) ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW;
}

/* 判断 LED 上下文是否已就绪 */
static bool mod_led_ctx_ready(const mod_led_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound;
}

/* 校验单个 LED 引脚配置项 */
static bool mod_led_check_item(const mod_led_hw_cfg_t *item)
{
    return (item != NULL) && (item->port != NULL) &&
           ((item->active_level == GPIO_LEVEL_LOW) || (item->active_level == GPIO_LEVEL_HIGH));
}

/* 获取默认 LED 上下文 */
mod_led_ctx_t *mod_led_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化 LED 上下文，可选立即绑定引脚表 */
bool mod_led_ctx_init(mod_led_ctx_t *ctx, const mod_led_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_led_bind(ctx, bind) : true;
    }

    return ret;
}

/* 反初始化 LED 上下文 */
void mod_led_ctx_deinit(mod_led_ctx_t *ctx)
{
    if (ctx != NULL)
    {
        mod_led_unbind(ctx);
        memset(ctx, 0, sizeof(*ctx));
    }
}

/* 绑定 LED 引脚映射表 */
bool mod_led_bind(mod_led_ctx_t *ctx, const mod_led_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) && (bind->map != NULL) && (bind->map_num == LED_MAX))
    {
        bool valid = true;

        for (uint8_t i = 0U; valid && (i < LED_MAX); i++)
            if (!mod_led_check_item(&bind->map[i]))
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

/* 解除 LED 绑定 */
void mod_led_unbind(mod_led_ctx_t *ctx)
{
    if ((ctx != NULL) && ctx->inited)
    {
        memset(ctx->map, 0, sizeof(ctx->map));
        ctx->bound = false;
    }
}

/* 查询 LED 模块是否已就绪 */
bool mod_led_is_bound(const mod_led_ctx_t *ctx)
{
    return mod_led_ctx_ready(ctx);
}

/* 上电熄灭全部 LED */
void mod_led_init(mod_led_ctx_t *ctx)
{
    if (mod_led_ctx_ready(ctx))
        for (uint8_t i = 0U; i < LED_MAX; i++)
            mod_led_off(ctx, (mod_led_id_e)i);
}

/* 点亮指定 LED */
void mod_led_on(mod_led_ctx_t *ctx, mod_led_id_e led)
{
    if (mod_led_ctx_ready(ctx) && mod_led_is_valid_id(led))
    {
        const mod_led_hw_cfg_t *cfg = &ctx->map[(uint8_t)led];
        drv_gpio_write(cfg->port, cfg->pin, cfg->active_level);
    }
}

/* 熄灭指定 LED */
void mod_led_off(mod_led_ctx_t *ctx, mod_led_id_e led)
{
    if (mod_led_ctx_ready(ctx) && mod_led_is_valid_id(led))
    {
        const mod_led_hw_cfg_t *cfg = &ctx->map[(uint8_t)led];
        drv_gpio_write(cfg->port, cfg->pin, mod_led_invert_level(cfg->active_level));
    }
}

/* 翻转指定 LED 状态 */
void mod_led_toggle(mod_led_ctx_t *ctx, mod_led_id_e led)
{
    if (mod_led_ctx_ready(ctx) && mod_led_is_valid_id(led))
    {
        const mod_led_hw_cfg_t *cfg = &ctx->map[(uint8_t)led];
        drv_gpio_toggle(cfg->port, cfg->pin);
    }
}
