/**
 * @file    task_key.h
 * @brief   按键扫描与事件分发任务接口
 */
#ifndef MTS_TASK_KEY_H
#define MTS_TASK_KEY_H

#include "cmsis_os2.h"
#include "mod_key.h"

#define TASK_KEY_PERIOD_MS      (MOD_KEY_SCAN_PERIOD_MS)
#define TASK_KEY_STARTUP_ENABLE (1U)

void StartKeyTask(void *argument);

#endif /* MTS_TASK_KEY_H */
