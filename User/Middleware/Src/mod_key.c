/**
 * @file    mod_key.c
 * @author  姜凯中
 * @version v1.00
 * @date    2026-03-24
 * @brief   按键模块实现（ctx 架构）。
 * @details
 * 1. 文件作用：实现按键上下文生命周期、映射绑定和驱动事件语义映射。
 * 2. 解耦边界：模块层不做任务调度，只输出可复用按键事件。
 * 3. 下层协作：通过 `drv_key` 做时序状态机，通过 `drv_gpio` 回调读取电平。
 */

#include "mod_key.h"

#include "drv_key.h"

#include <string.h>

static mod_key_ctx_t s_default_ctx;
static mod_key_ctx_t *s_active_ctx;

/**
 * @brief 毫秒转换为扫描 tick（向上取整，最小 1）。
 * @param ms 毫秒值。
 * @return uint16_t tick 数。
 */
static uint16_t mod_key_ms_to_ticks(uint16_t ms)
{
    uint16_t ticks = 1U;

    if (MOD_KEY_SCAN_PERIOD_MS == 0U)
    {
        return 1U;
    }

    ticks = (uint16_t)((ms + MOD_KEY_SCAN_PERIOD_MS - 1U) / MOD_KEY_SCAN_PERIOD_MS);

    if (ticks == 0U)
    {
        ticks = 1U;
    }

    return ticks;
}

/**
 * @brief 判断上下文是否可用于扫描。
 * @param ctx 目标上下文。
 * @return true 可用。
 * @return false 不可用。
 */
static bool mod_key_ctx_ready(const mod_key_ctx_t *ctx)
{
    return ((ctx != NULL) && ctx->inited && ctx->bound && (ctx == s_active_ctx));
}

/**
 * @brief 校验单个按键映射项。
 * @param item 映射项指针。
 * @return true 合法。
 * @return false 非法。
 */
static bool mod_key_check_item(const mod_key_hw_cfg_t *item)
{
    if ((item == NULL) || (item->port == NULL))
    {
        return false;
    }

    if ((item->active_level != GPIO_LEVEL_LOW) && (item->active_level != GPIO_LEVEL_HIGH))
    {
        return false;
    }

    if ((item->click_event == MOD_KEY_EVENT_NONE) ||
        (item->double_event == MOD_KEY_EVENT_NONE) ||
        (item->long_event == MOD_KEY_EVENT_NONE))
    {
        return false;
    }

    return true;
}

/**
 * @brief 提供给 drv_key 的按键电平读取回调。
 * @param key_id 按键索引。
 * @param user_arg 模块上下文指针。
 * @return true 按下。
 * @return false 未按下或参数非法。
 */
static bool mod_key_read_cb(uint8_t key_id, void *user_arg)
{
    mod_key_ctx_t *ctx = (mod_key_ctx_t *)user_arg;
    const mod_key_hw_cfg_t *item = NULL;
    gpio_level_e level = GPIO_LEVEL_LOW;

    if (!mod_key_ctx_ready(ctx) || (key_id >= ctx->key_num))
    {
        return false;
    }

    item = &ctx->map[key_id];
    level = drv_gpio_read(item->port, item->pin);

    return (level == item->active_level);
}

mod_key_ctx_t *mod_key_get_default_ctx(void)
{
    return &s_default_ctx;
}

bool mod_key_ctx_init(mod_key_ctx_t *ctx, const mod_key_bind_t *bind)
{
    if (ctx == NULL)
    {
        return false;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->inited = true;

    if (bind != NULL)
    {
        return mod_key_bind(ctx, bind);
    }

    return true;
}

void mod_key_ctx_deinit(mod_key_ctx_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }

    mod_key_unbind(ctx);
    memset(ctx, 0, sizeof(*ctx));
}

bool mod_key_bind(mod_key_ctx_t *ctx, const mod_key_bind_t *bind)
{
    drv_key_cfg_t cfg;

    if ((ctx == NULL) || (!ctx->inited) || (bind == NULL) || (bind->map == NULL) ||
        (bind->key_num == 0U) || (bind->key_num > MOD_KEY_MAX_NUM))
    {
        return false;
    }

    if ((s_active_ctx != NULL) && (s_active_ctx != ctx))
    {
        return false;
    }

    for (uint8_t i = 0U; i < bind->key_num; i++)
    {
        if (!mod_key_check_item(&bind->map[i]))
        {
            return false;
        }
    }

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

    if (!drv_key_init(&cfg))
    {
        memset(ctx->map, 0, sizeof(ctx->map));
        ctx->key_num = 0U;
        ctx->bound = false;
        return false;
    }

    s_active_ctx = ctx;
    ctx->bound = true;

    return true;
}

void mod_key_unbind(mod_key_ctx_t *ctx)
{
    if ((ctx == NULL) || (!ctx->inited))
    {
        return;
    }

    if (s_active_ctx == ctx)
    {
        s_active_ctx = NULL;
    }

    memset(ctx->map, 0, sizeof(ctx->map));
    ctx->key_num = 0U;
    ctx->bound = false;
}

bool mod_key_is_bound(const mod_key_ctx_t *ctx)
{
    return mod_key_ctx_ready(ctx);
}

mod_key_event_e mod_key_scan(mod_key_ctx_t *ctx)
{
    drv_key_event_t drv_evt;
    const mod_key_hw_cfg_t *item = NULL;

    if (!mod_key_ctx_ready(ctx))
    {
        return MOD_KEY_EVENT_NONE;
    }

    if (!drv_key_scan(&drv_evt))
    {
        return MOD_KEY_EVENT_NONE;
    }

    if ((drv_evt.type == DRV_KEY_EVENT_NONE) || (drv_evt.key_id >= ctx->key_num))
    {
        return MOD_KEY_EVENT_NONE;
    }

    item = &ctx->map[drv_evt.key_id];
    switch (drv_evt.type)
    {
    case DRV_KEY_EVENT_CLICK:
        return item->click_event;

    case DRV_KEY_EVENT_DOUBLE_CLICK:
        return item->double_event;

    case DRV_KEY_EVENT_LONG_PRESS:
        return item->long_event;

    case DRV_KEY_EVENT_NONE:
    default:
        return MOD_KEY_EVENT_NONE;
    }
}
