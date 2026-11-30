/**
 * @file    mod_key.c
 * @brief   按键业务模块实现（引脚映射与 drv_key 事件语义转换）
 */
#include "mod_key.h"
#include "drv_key.h"
#include <string.h>

static mod_key_ctx_t s_default_ctx;
static mod_key_ctx_t *s_active_ctx;

/* 将毫秒时长换算为按键扫描 tick（向上取整，最小 1） */
static uint16_t mod_key_ms_to_ticks(uint16_t ms)
{
    uint16_t ticks = 1U;

    if (MOD_KEY_SCAN_PERIOD_MS > 0U)
    {
        ticks = (uint16_t)((ms + MOD_KEY_SCAN_PERIOD_MS - 1U) / MOD_KEY_SCAN_PERIOD_MS);
        if (ticks == 0U)
            ticks = 1U;
    }

    return ticks;
}

/* 判断按键模块上下文是否已激活并可扫描 */
static bool mod_key_ctx_ready(const mod_key_ctx_t *ctx)
{
    return (ctx != NULL) && ctx->inited && ctx->bound && (ctx == s_active_ctx);
}

/* 校验单个按键硬件配置项 */
static bool mod_key_check_item(const mod_key_hw_cfg_t *item)
{
    return (item != NULL) && (item->port != NULL) &&
           ((item->active_level == GPIO_LEVEL_LOW) || (item->active_level == GPIO_LEVEL_HIGH)) &&
           (item->click_event != MOD_KEY_EVENT_NONE) &&
           (item->double_event != MOD_KEY_EVENT_NONE) &&
           (item->long_event != MOD_KEY_EVENT_NONE);
}

/* 注入给 drv_key 的底层电平读取回调 */
static bool mod_key_read_cb(uint8_t key_id, void *user_arg)
{
    bool pressed = false;
    mod_key_ctx_t *ctx = (mod_key_ctx_t *)user_arg;

    if (mod_key_ctx_ready(ctx) && (key_id < ctx->key_num))
    {
        const mod_key_hw_cfg_t *item = &ctx->map[key_id];
        pressed = (drv_gpio_read(item->port, item->pin) == item->active_level);
    }

    return pressed;
}

/* 获取默认按键模块上下文 */
mod_key_ctx_t *mod_key_get_default_ctx(void)
{
    return &s_default_ctx;
}

/* 初始化按键模块上下文，可选立即绑定引脚表 */
bool mod_key_ctx_init(mod_key_ctx_t *ctx, const mod_key_bind_t *bind)
{
    bool ret = false;

    if (ctx != NULL)
    {
        memset(ctx, 0, sizeof(*ctx));
        ctx->inited = true;
        ret = (bind != NULL) ? mod_key_bind(ctx, bind) : true;
    }

    return ret;
}

/* 反初始化按键模块上下文 */
void mod_key_ctx_deinit(mod_key_ctx_t *ctx)
{
    if (ctx != NULL)
    {
        mod_key_unbind(ctx);
        memset(ctx, 0, sizeof(*ctx));
    }
}

/* 绑定按键引脚映射表并初始化底层状态机驱动 */
bool mod_key_bind(mod_key_ctx_t *ctx, const mod_key_bind_t *bind)
{
    bool ret = false;

    if ((ctx != NULL) && ctx->inited && (bind != NULL) && (bind->map != NULL) &&
        (bind->key_num > 0U) && (bind->key_num <= MOD_KEY_MAX_NUM) &&
        ((s_active_ctx == NULL) || (s_active_ctx == ctx)))
    {
        bool valid = true;

        for (uint8_t i = 0U; valid && (i < bind->key_num); i++)
            if (!mod_key_check_item(&bind->map[i]))
                valid = false;

        if (valid)
        {
            drv_key_cfg_t cfg;

            memset(ctx->map, 0, sizeof(ctx->map));
            memcpy(ctx->map, bind->map, (uint32_t)bind->key_num * sizeof(mod_key_hw_cfg_t));
            ctx->key_num = bind->key_num;

            memset(&cfg, 0, sizeof(cfg));
            cfg.key_num = ctx->key_num;
            cfg.debounce_ticks = mod_key_ms_to_ticks(MOD_KEY_DEBOUNCE_MS);
            cfg.long_press_ticks = mod_key_ms_to_ticks(MOD_KEY_LONG_PRESS_MS);
            cfg.double_click_ticks = mod_key_ms_to_ticks(MOD_KEY_DOUBLE_CLICK_MS);
            cfg.read_cb = mod_key_read_cb;
            cfg.user_arg = ctx;

            if (drv_key_init(&cfg))
            {
                s_active_ctx = ctx;
                ctx->bound = true;
                ret = true;
            }
            else
            {
                memset(ctx->map, 0, sizeof(ctx->map));
                ctx->key_num = 0U;
                ctx->bound = false;
            }
        }
    }

    return ret;
}

/* 解除按键模块绑定 */
void mod_key_unbind(mod_key_ctx_t *ctx)
{
    if ((ctx != NULL) && ctx->inited)
    {
        if (s_active_ctx == ctx)
            s_active_ctx = NULL;

        memset(ctx->map, 0, sizeof(ctx->map));
        ctx->key_num = 0U;
        ctx->bound = false;
    }
}

/* 查询按键模块是否已就绪 */
bool mod_key_is_bound(const mod_key_ctx_t *ctx)
{
    return mod_key_ctx_ready(ctx);
}

/* 扫描一次底层按键并映射为业务按键事件 */
mod_key_event_e mod_key_scan(mod_key_ctx_t *ctx)
{
    mod_key_event_e evt = MOD_KEY_EVENT_NONE;

    if (mod_key_ctx_ready(ctx))
    {
        drv_key_event_t drv_evt;

        if (drv_key_scan(&drv_evt) &&
            (drv_evt.type != DRV_KEY_EVENT_NONE) && (drv_evt.key_id < ctx->key_num))
        {
            const mod_key_hw_cfg_t *item = &ctx->map[drv_evt.key_id];

            switch (drv_evt.type)
            {
            case DRV_KEY_EVENT_CLICK:
                evt = item->click_event;
                break;
            case DRV_KEY_EVENT_DOUBLE_CLICK:
                evt = item->double_event;
                break;
            case DRV_KEY_EVENT_LONG_PRESS:
                evt = item->long_event;
                break;
            default:
                break;
            }
        }
    }

    return evt;
}
