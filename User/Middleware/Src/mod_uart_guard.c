/**
 * @file    mod_uart_guard.c
 * @brief   UART 端口归属防冲突登记表实现（FreeRTOS BASEPRI 临界区保护）
 */
#include "mod_uart_guard.h"
#include "rtos_critical.h"
#include <stddef.h>

typedef struct
{
    mod_uart_owner_e owner; /* 当前占用该端口的模块类型 */
    const void *ctx;        /* 当前占用该端口的上下文指针 */
} uart_slot_t;

static uart_slot_t s_uart_slots[DRV_UART_PORT_COUNT];

/* 解析 UART 句柄对应的内部端口索引 */
static int8_t resolve_port_idx(UART_HandleTypeDef *huart)
{
    int8_t idx = -1;

    if ((huart != NULL) && (huart->Instance != NULL))
        idx = drv_uart_get_port_index(huart->Instance);

    return idx;
}

/* 申请指定 UART 端口的归属权（同模块同上下文允许重复申请） */
bool mod_uart_guard_claim(UART_HandleTypeDef *huart, mod_uart_owner_e owner, const void *ctx)
{
    bool ok = false;
    int8_t idx = resolve_port_idx(huart);

    if ((idx >= 0) && (owner != MOD_UART_OWNER_NONE) && (ctx != NULL))
    {
        rtos_crit_state_t crit = rtos_critical_enter();
        if ((s_uart_slots[idx].owner == MOD_UART_OWNER_NONE) ||
            ((s_uart_slots[idx].owner == owner) && (s_uart_slots[idx].ctx == ctx)))
        {
            s_uart_slots[idx].owner = owner;
            s_uart_slots[idx].ctx = ctx;
            ok = true;
        }
        rtos_critical_exit(crit);
    }

    return ok;
}

/* 释放指定 UART 端口的归属权 */
bool mod_uart_guard_release(UART_HandleTypeDef *huart, mod_uart_owner_e owner, const void *ctx)
{
    bool ok = false;
    int8_t idx = resolve_port_idx(huart);

    if ((idx >= 0) && (owner != MOD_UART_OWNER_NONE) && (ctx != NULL))
    {
        rtos_crit_state_t crit = rtos_critical_enter();
        if ((s_uart_slots[idx].owner == owner) && (s_uart_slots[idx].ctx == ctx))
        {
            s_uart_slots[idx].owner = MOD_UART_OWNER_NONE;
            s_uart_slots[idx].ctx = NULL;
            ok = true;
        }
        rtos_critical_exit(crit);
    }

    return ok;
}

/* 查询指定 UART 端口当前归属者 */
mod_uart_owner_e mod_uart_guard_get_owner(UART_HandleTypeDef *huart)
{
    mod_uart_owner_e owner = MOD_UART_OWNER_NONE;
    int8_t idx = resolve_port_idx(huart);

    if (idx >= 0)
    {
        rtos_crit_state_t crit = rtos_critical_enter();
        owner = s_uart_slots[idx].owner;
        rtos_critical_exit(crit);
    }

    return owner;
}
