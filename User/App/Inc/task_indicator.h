/**
 * @file    task_indicator.h
 * @brief   声光与激光指示任务接口（LED 灯效、蜂鸣器与激光继电器）
 */
#ifndef MTS_TASK_INDICATOR_H
#define MTS_TASK_INDICATOR_H

#include "cmsis_os2.h"
#include "mod_led.h"
#include "mod_relay.h"

#define TASK_GPIO_PERIOD_MS         (20U)
#define TASK_GPIO_STARTUP_ENABLE    (1U)
#define TASK_GPIO_KEY_FLASH_MS      (120U)
#define TASK_GPIO_KEY_BEEP_MS       (90U)
#define TASK_GPIO_ON_GREEN_BLINK_MS (300U)
#define TASK_GPIO_STOP_RED_BLINK_MS (250U)
#define TASK_GPIO_STOP_BUZZER_ON_MS (90U)
#define TASK_GPIO_STOP_BUZZER_OFF_MS (210U)

void task_indicator_trigger_beep(void);
void StartGpioTask(void *argument);

#endif /* MTS_TASK_INDICATOR_H */
