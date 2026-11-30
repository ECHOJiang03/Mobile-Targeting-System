/**
 * @file    task_key.c
 * @brief   按键扫描与事件分发任务（通过消息队列与事件接口解耦下游任务）
 */
#include "task_key.h"
#include "task_chassis.h"
#include "task_indicator.h"
#include "task_init.h"

/* 按键任务主循环：周期扫描消抖事件并投递到底盘队列与声光反馈任务 */
void StartKeyTask(void *argument)
{
    mod_key_ctx_t *key_ctx = mod_key_get_default_ctx();

    (void)argument;

    task_wait_init_done();

#if (TASK_KEY_STARTUP_ENABLE == 0U)
    (void)osThreadSuspend(osThreadGetId());
    for (;;)
        osDelay(osWaitForever);
#endif

    for (;;)
    {
        mod_key_event_e evt = mod_key_scan(key_ctx);

        if (evt != MOD_KEY_EVENT_NONE)
            task_indicator_trigger_beep();

        switch (evt)
        {
        case MOD_KEY_EVENT_2_CLICK:
            (void)task_chassis_post_cmd(CHASSIS_CMD_RESET);
            break;

        case MOD_KEY_EVENT_3_CLICK:
            (void)task_chassis_post_cmd(CHASSIS_CMD_MODE_NEXT);
            break;

        case MOD_KEY_EVENT_3_DOUBLE_CLICK:
            (void)task_chassis_post_cmd(CHASSIS_CMD_TOGGLE_RUN);
            break;

        default:
            break;
        }

        osDelay(TASK_KEY_PERIOD_MS);
    }
}
