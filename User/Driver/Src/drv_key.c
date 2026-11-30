/**
 * @file    drv_key.c
 * @brief   通用按键消抖与单击/双击/长按状态机驱动
 */
#include "drv_key.h"
#include <string.h>

typedef enum
{
    KEY_ST_IDLE = 0U,
    KEY_ST_PRESS_DEBOUNCE,
    KEY_ST_PRESSED,
    KEY_ST_RELEASE_DEBOUNCE,
    KEY_ST_WAIT_SECOND,
    KEY_ST_SECOND_PRESS_DEBOUNCE,
    KEY_ST_SECOND_PRESSED,
    KEY_ST_SECOND_RELEASE_DEBOUNCE
} key_fsm_state_e;

typedef struct
{
    key_fsm_state_e state;  /* 当前状态机状态 */
    uint16_t debounce_cnt;  /* 消抖计数 */
    uint16_t press_ticks;   /* 持续按下计数（用于长按判定） */
    uint16_t wait_ticks;    /* 双击等待窗口计数 */
    bool long_reported;     /* 本次按压是否已上报长按 */
} key_runtime_t;

static drv_key_cfg_t s_key_cfg;
static key_runtime_t s_keys[DRV_KEY_MAX_NUM];
static bool s_key_inited = false;
static drv_key_event_t s_pending_evt = {0U, DRV_KEY_EVENT_NONE};

/* 写入待上报事件槽（不覆盖尚未被消费的事件） */
static void key_push_event(uint8_t key_id, drv_key_event_type_e type)
{
    if (s_pending_evt.type == DRV_KEY_EVENT_NONE)
    {
        s_pending_evt.key_id = key_id;
        s_pending_evt.type = type;
    }
}

/* 复位单个按键的运行时状态 */
static void key_reset_obj(key_runtime_t *obj)
{
    obj->state = KEY_ST_IDLE;
    obj->debounce_cnt = 0U;
    obj->press_ticks = 0U;
    obj->wait_ticks = 0U;
    obj->long_reported = false;
}

/* 推进单个按键的状态机一步 */
static void key_step_fsm(uint8_t key_id, key_runtime_t *obj, bool pressed)
{
    switch (obj->state)
    {
    case KEY_ST_IDLE:
        if (pressed)
        {
            obj->debounce_cnt = 1U;
            obj->state = KEY_ST_PRESS_DEBOUNCE;
        }
        break;

    case KEY_ST_PRESS_DEBOUNCE:
        if (!pressed)
            key_reset_obj(obj);
        else if (++obj->debounce_cnt >= s_key_cfg.debounce_ticks)
        {
            obj->press_ticks = 0U;
            obj->long_reported = false;
            obj->state = KEY_ST_PRESSED;
        }
        break;

    case KEY_ST_PRESSED:
        if (pressed)
        {
            if ((s_key_cfg.long_press_ticks > 0U) && !obj->long_reported &&
                (++obj->press_ticks >= s_key_cfg.long_press_ticks))
            {
                obj->long_reported = true;
                key_push_event(key_id, DRV_KEY_EVENT_LONG_PRESS);
            }
        }
        else
        {
            obj->debounce_cnt = 1U;
            obj->state = KEY_ST_RELEASE_DEBOUNCE;
        }
        break;

    case KEY_ST_RELEASE_DEBOUNCE:
        if (pressed)
            obj->state = KEY_ST_PRESSED;
        else if (++obj->debounce_cnt >= s_key_cfg.debounce_ticks)
        {
            if (obj->long_reported)
                key_reset_obj(obj);
            else if (s_key_cfg.double_click_ticks > 0U)
            {
                obj->wait_ticks = 0U;
                obj->state = KEY_ST_WAIT_SECOND;
            }
            else
            {
                key_push_event(key_id, DRV_KEY_EVENT_CLICK);
                key_reset_obj(obj);
            }
        }
        break;

    case KEY_ST_WAIT_SECOND:
        if (pressed)
        {
            obj->debounce_cnt = 1U;
            obj->state = KEY_ST_SECOND_PRESS_DEBOUNCE;
        }
        else if (++obj->wait_ticks >= s_key_cfg.double_click_ticks)
        {
            key_push_event(key_id, DRV_KEY_EVENT_CLICK);
            key_reset_obj(obj);
        }
        break;

    case KEY_ST_SECOND_PRESS_DEBOUNCE:
        if (!pressed)
            obj->state = KEY_ST_WAIT_SECOND;
        else if (++obj->debounce_cnt >= s_key_cfg.debounce_ticks)
            obj->state = KEY_ST_SECOND_PRESSED;
        break;

    case KEY_ST_SECOND_PRESSED:
        if (!pressed)
        {
            obj->debounce_cnt = 1U;
            obj->state = KEY_ST_SECOND_RELEASE_DEBOUNCE;
        }
        break;

    case KEY_ST_SECOND_RELEASE_DEBOUNCE:
        if (pressed)
            obj->state = KEY_ST_SECOND_PRESSED;
        else if (++obj->debounce_cnt >= s_key_cfg.debounce_ticks)
        {
            key_push_event(key_id, DRV_KEY_EVENT_DOUBLE_CLICK);
            key_reset_obj(obj);
        }
        break;

    default:
        key_reset_obj(obj);
        break;
    }
}

/* 初始化通用按键驱动配置 */
bool drv_key_init(const drv_key_cfg_t *cfg)
{
    bool ret = false;

    if ((cfg != NULL) && (cfg->key_num > 0U) &&
        (cfg->key_num <= DRV_KEY_MAX_NUM) && (cfg->read_cb != NULL))
    {
        s_key_cfg = *cfg;
        if (s_key_cfg.debounce_ticks == 0U)
            s_key_cfg.debounce_ticks = DRV_KEY_DEFAULT_DEBOUNCE_TICKS;

        memset(s_keys, 0, sizeof(s_keys));
        s_pending_evt.key_id = 0U;
        s_pending_evt.type = DRV_KEY_EVENT_NONE;
        s_key_inited = true;
        ret = true;
    }

    return ret;
}

/* 周期扫描全部按键并弹出当前产生的事件 */
bool drv_key_scan(drv_key_event_t *out_event)
{
    bool ret = false;

    if (s_key_inited && (out_event != NULL))
    {
        for (uint8_t i = 0U; i < s_key_cfg.key_num; i++)
        {
            bool pressed = s_key_cfg.read_cb(i, s_key_cfg.user_arg);
            key_step_fsm(i, &s_keys[i], pressed);
        }

        *out_event = s_pending_evt;
        s_pending_evt.key_id = 0U;
        s_pending_evt.type = DRV_KEY_EVENT_NONE;
        ret = true;
    }

    return ret;
}
