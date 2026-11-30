/**
 * @file    task_chassis.h
 * @brief   底盘运动控制任务接口（FreeRTOS 命令消息队列 + 四态状态机 + 直线/循迹闭环）
 */
#ifndef MTS_TASK_CHASSIS_H
#define MTS_TASK_CHASSIS_H

#include "cmsis_os2.h"
#include "mod_motor.h"
#include "mod_grayscale.h"
#include "pid_config.h"
#include "pid_inc.h"
#include "pid_pos.h"
#include <stdbool.h>
#include <stdint.h>

#define TASK_CHASSIS_PERIOD_MS       (20U)
#define TASK_CHASSIS_PREPARE_MS      (3000U)
#define TASK_CHASSIS_STARTUP_ENABLE  (1U)
#define TASK_CHASSIS_VOFA_ENABLE     (0U)
#define TASK_CHASSIS_VOFA_TAG        ("ChassisState")

typedef enum
{
    CHASSIS_MODE_IDLE = 0U,
    CHASSIS_MODE_STRAIGHT = 1U,
    CHASSIS_MODE_TRACK = 2U,
    CHASSIS_MODE_COUNT = 3U
} chassis_mode_e;

typedef enum
{
    CHASSIS_STATE_OFF = 0U,
    CHASSIS_STATE_PREPARE = 1U,
    CHASSIS_STATE_ON = 2U,
    CHASSIS_STATE_STOP = 3U
} chassis_state_e;

typedef enum
{
    CHASSIS_CMD_RESET = 0U,      /* 复位模式与运行态（急停回 IDLE/OFF） */
    CHASSIS_CMD_MODE_NEXT = 1U,  /* 循环切换运行模式并回 OFF */
    CHASSIS_CMD_TOGGLE_RUN = 2U  /* OFF->PREPARE，或 PREPARE/ON->OFF */
} chassis_cmd_e;

void task_chassis_init(void);
bool task_chassis_post_cmd(chassis_cmd_e cmd);
uint8_t task_chassis_get_mode(void);
uint8_t task_chassis_get_state(void);
bool task_chassis_is_running(void);

void StartDccTask(void *argument);

#endif /* MTS_TASK_CHASSIS_H */
