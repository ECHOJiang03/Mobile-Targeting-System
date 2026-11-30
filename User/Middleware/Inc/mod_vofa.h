/**
 * @file    mod_vofa.h
 * @brief   VOFA 串口调试协议模块接口（FireWater 文本波形上报 + 命令接收）
 */
#ifndef MTS_MOD_VOFA_H
#define MTS_MOD_VOFA_H

#include "drv_uart.h"
#include "cmsis_os2.h"
#include <stdbool.h>
#include <stdint.h>

#define MOD_VOFA_TX_BUF_SIZE         (256U)
#define MOD_VOFA_RX_BUF_SIZE         (64U)
#define MOD_VOFA_TX_MUTEX_TIMEOUT_MS (5U)

typedef enum
{
    VOFA_CMD_NONE = 0,
    VOFA_CMD_START,
    VOFA_CMD_STOP
} vofa_cmd_id_t;

typedef struct
{
    UART_HandleTypeDef *huart;
    osMutexId_t tx_mutex;
} mod_vofa_bind_t;

typedef struct
{
    bool inited;
    bool bound;
    mod_vofa_bind_t bind;
    volatile vofa_cmd_id_t last_cmd;
    char tx_buf[MOD_VOFA_TX_BUF_SIZE];
    uint8_t rx_buf[MOD_VOFA_RX_BUF_SIZE];
} mod_vofa_ctx_t;

mod_vofa_ctx_t *mod_vofa_get_default_ctx(void);
bool mod_vofa_ctx_init(mod_vofa_ctx_t *ctx, const mod_vofa_bind_t *bind);
bool mod_vofa_bind(mod_vofa_ctx_t *ctx, const mod_vofa_bind_t *bind);
void mod_vofa_unbind(mod_vofa_ctx_t *ctx);
bool mod_vofa_is_bound(const mod_vofa_ctx_t *ctx);

vofa_cmd_id_t mod_vofa_get_command_ctx(mod_vofa_ctx_t *ctx);
bool mod_vofa_send_float_ctx(mod_vofa_ctx_t *ctx, const char *tag, const float *arr, uint16_t n);
bool mod_vofa_send_int_ctx(mod_vofa_ctx_t *ctx, const char *tag, const int32_t *arr, uint16_t n);
bool mod_vofa_send_string_ctx(mod_vofa_ctx_t *ctx, const char *str);

#endif /* MTS_MOD_VOFA_H */
