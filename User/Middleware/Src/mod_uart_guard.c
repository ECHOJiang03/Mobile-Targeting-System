/**
 * @file    mod_uart_guard.c
 * @brief   UART 端口归属防冲突登记表实现（FreeRTOS BASEPRI 临界区保护）
 */
#include "mod_uart_guard.h"
#include "rtos_critical.h"
#include <stddef.h>

typedef struct
{
    mod_uart_owner_e owner;
    const void *ctx;
} uart_slot_t;

static uart_slot_t s_uart_slots[DRV_UART_PORT_COUNT];

static int8_t resolve_port_idx(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->Instance == NULL))
    {
        return -1;
    }
    return drv_uart_get_port_index(huart->Instance);
}

bool mod_uart_guard_claim(UART_HandleTypeDef *huart, mod_uart_owner_e owner, const void *ctx)
{
    int8_t idx = resolve_port_idx(huart);
    rtos_crit_state_t crit;
    bool ok = false;

    if ((idx < 0) || (owner == MOD_UART_OWNER_NONE) || (ctx == NULL))
    {
        return false;
    }

    crit = rtos_critical_enter();
    if ((s_uart_slots[idx].owner == MOD_UART_OWNER_NONE) ||
        ((s_uart_slots[idx].owner == owner) && (s_uart_slots[idx].ctx == ctx)))
    {
        s_uart_slots[idx].owner = owner;
        s_uart_slots[idx].ctx = ctx;
        ok = true;
    }
    rtos_critical_exit(crit);
    return ok;
}

bool mod_uart_guard_release(UART_HandleTypeDef *huart, mod_uart_owner_e owner, const void *ctx)
{
    int8_t idx = resolve_port_idx(huart);
    rtos_crit_state_t crit;
    bool ok = false;

    if ((idx < 0) || (owner == MOD_UART_OWNER_NONE) || (ctx == NULL))
    {
        return false;
    }

    crit = rtos_critical_enter();
    if ((s_uart_slots[idx].owner == owner) && (s_uart_slots[idx].ctx == ctx))
    {
        s_uart_slots[idx].owner = MOD_UART_OWNER_NONE;
        s_uart_slots[idx].ctx = NULL;
        ok = true;
    }
    rtos_critical_exit(crit);
    return ok;
}

mod_uart_owner_e mod_uart_guard_get_owner(UART_HandleTypeDef *huart)
{
    int8_t idx = resolve_port_idx(huart);
    rtos_crit_state_t crit;
    mod_uart_owner_e owner;

    if (idx < 0)
    {
        return MOD_UART_OWNER_NONE;
    }

    crit = rtos_critical_enter();
    owner = s_uart_slots[idx].owner;
    rtos_critical_exit(crit);
    return owner;
}
