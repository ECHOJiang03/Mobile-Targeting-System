/**
 * @file    mod_stepper.h
 * @brief   闭环步进电机串口协议模块接口（EMM V5 协议：使能/速度/位置/停机）
 */
#ifndef MTS_MOD_STEPPER_H
#define MTS_MOD_STEPPER_H

#include "drv_uart.h"
#include "cmsis_os2.h"
#include <stdbool.h>
#include <stdint.h>

#define MOD_STEPPER_FRAME_TAIL           (0x6BU)
#define MOD_STEPPER_VEL_MAX_RPM          (5000U)
#define MOD_STEPPER_TX_BUF_SIZE          (32U)
#define MOD_STEPPER_TX_ACTIVE_TIMEOUT_MS (50U)
#define MOD_STEPPER_TX_MUTEX_TIMEOUT_MS  (5U)

typedef enum
{
    MOD_STEPPER_DIR_CW = 0U,
    MOD_STEPPER_DIR_CCW = 1U
} mod_stepper_dir_e;

typedef struct
{
    UART_HandleTypeDef *huart;
    osMutexId_t tx_mutex;
    uint8_t driver_addr;
} mod_stepper_bind_t;

typedef struct
{
    bool inited;
    bool bound;
    mod_stepper_bind_t bind;

    uint8_t tx_buf[MOD_STEPPER_TX_BUF_SIZE];
    bool tx_active;
    uint32_t tx_active_tick;

    uint32_t tx_ok_count;
    uint32_t tx_fail_count;
} mod_stepper_ctx_t;

bool mod_stepper_ctx_init(mod_stepper_ctx_t *ctx, const mod_stepper_bind_t *bind);
bool mod_stepper_bind(mod_stepper_ctx_t *ctx, const mod_stepper_bind_t *bind);
void mod_stepper_unbind(mod_stepper_ctx_t *ctx);
bool mod_stepper_is_bound(const mod_stepper_ctx_t *ctx);
void mod_stepper_process(mod_stepper_ctx_t *ctx);

bool mod_stepper_send_raw(mod_stepper_ctx_t *ctx, const uint8_t *buf, uint16_t len);
bool mod_stepper_enable(mod_stepper_ctx_t *ctx, bool enable, bool sync_flag);
bool mod_stepper_velocity(mod_stepper_ctx_t *ctx, mod_stepper_dir_e dir, uint16_t vel_rpm, uint8_t acc, bool sync_flag);
bool mod_stepper_position(mod_stepper_ctx_t *ctx, mod_stepper_dir_e dir, uint16_t vel_rpm, uint8_t acc, uint32_t pulse, bool absolute_mode, bool sync_flag);
bool mod_stepper_stop(mod_stepper_ctx_t *ctx, bool sync_flag);

#endif /* MTS_MOD_STEPPER_H */
