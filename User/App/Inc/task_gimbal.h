/**
 * @file    task_gimbal.h
 * @brief   双轴打靶云台控制任务接口（硬件句柄由 task_init 注入，业务层零硬件依赖）
 */
#ifndef MTS_TASK_GIMBAL_H
#define MTS_TASK_GIMBAL_H

#include "cmsis_os2.h"
#include "mod_k230.h"
#include "mod_stepper.h"
#include <stdbool.h>
#include <stdint.h>

#define TASK_GIMBAL_PERIOD_MS                (10U)
#define TASK_GIMBAL_FRAME_TIMEOUT_MS         (35U) /* 视觉帧超时保护阈值（ms） */
#define TASK_GIMBAL_STARTUP_ENABLE           (1U)
#define TASK_GIMBAL_VOFA_ENABLE              (1U)
#define TASK_GIMBAL_VOFA_TAG                 ("GimbalErr")

#define TASK_GIMBAL_AXIS_X_ID                (1U)
#define TASK_GIMBAL_AXIS_Y_ID                (2U)
#define TASK_GIMBAL_ENABLE_X_AXIS            (1U)
#define TASK_GIMBAL_ENABLE_Y_AXIS            (1U)
#define TASK_GIMBAL_X_DRIVER_ADDR            (1U)
#define TASK_GIMBAL_Y_DRIVER_ADDR            (1U)

#define TASK_GIMBAL_PULSE_PER_REV            (3200U)
#define TASK_GIMBAL_VEL_MAX_RPM              (50U)
#define TASK_GIMBAL_POS_MAX_RPM              (300U)

#define TASK_GIMBAL_POS_PID_KP               (0.20f)
#define TASK_GIMBAL_POS_PID_KI               (0.0012f)
#define TASK_GIMBAL_POS_PID_KD               (0.00f)
#define TASK_GIMBAL_POS_PID_OUT_MAX_PULSE    (200.0f)
#define TASK_GIMBAL_POS_PID_INTEGRAL_MAX     (6000.0f)

#define TASK_GIMBAL_ERR_DEADBAND             (1)
#define TASK_GIMBAL_KP_ONLY_ERR_THRESH       (10)
#define TASK_GIMBAL_KP_ONLY_KP               (0.12f)

#define TASK_GIMBAL_FEEDFORWARD_ENABLE       (1U)
#define TASK_GIMBAL_FF_X_GAIN                (0.20f)
#define TASK_GIMBAL_FF_Y_GAIN                (0.00f)
#define TASK_GIMBAL_FF_MAX_PULSE             (80.0f)
#define TASK_GIMBAL_FF_LPF_ALPHA             (0.70f)

#define TASK_GIMBAL_X_LIMIT_PULSE            (800)
#define TASK_GIMBAL_Y_LIMIT_PULSE            (400)
#define TASK_GIMBAL_X_DIR_INVERT             (0U)
#define TASK_GIMBAL_Y_DIR_INVERT             (0U)

typedef struct
{
    bool configured;
    bool k230_bound;
    bool vofa_bound;
    bool x_axis_bound;
    bool y_axis_bound;

    uint8_t chassis_mode;
    uint8_t chassis_state;

    uint8_t motor1_id;
    int16_t err_x;
    uint8_t motor2_id;
    int16_t err_y;
    uint32_t last_frame_tick;

    int32_t x_pos_pulse;
    int32_t y_pos_pulse;
    uint32_t frame_update_count;
    uint32_t x_cmd_ok_count;
    uint32_t y_cmd_ok_count;
    uint32_t x_cmd_drop_count;
    uint32_t y_cmd_drop_count;
} task_gimbal_state_t;

bool task_gimbal_init(UART_HandleTypeDef *x_huart, UART_HandleTypeDef *y_huart, osMutexId_t tx_mutex);
bool task_gimbal_is_ready(void);
const task_gimbal_state_t *task_gimbal_get_state(void);

void StartStepperTask(void *argument);

#endif /* MTS_TASK_GIMBAL_H */
