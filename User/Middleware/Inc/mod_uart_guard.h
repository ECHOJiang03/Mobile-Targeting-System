/**
 * @file    mod_uart_guard.h
 * @brief   UART 端口归属防冲突登记表（防止多模块误绑同一串口）
 */
#ifndef MTS_MOD_UART_GUARD_H
#define MTS_MOD_UART_GUARD_H

#include "drv_uart.h"
#include <stdbool.h>

typedef enum
{
    MOD_UART_OWNER_NONE = 0U,
    MOD_UART_OWNER_VOFA,
    MOD_UART_OWNER_K230,
    MOD_UART_OWNER_STEPPER
} mod_uart_owner_e;

bool mod_uart_guard_claim(UART_HandleTypeDef *huart, mod_uart_owner_e owner, const void *ctx);
bool mod_uart_guard_release(UART_HandleTypeDef *huart, mod_uart_owner_e owner, const void *ctx);
mod_uart_owner_e mod_uart_guard_get_owner(UART_HandleTypeDef *huart);

#endif /* MTS_MOD_UART_GUARD_H */
