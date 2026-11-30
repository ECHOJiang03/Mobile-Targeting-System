/**
 * @file    task_test.c
 * @brief   预留 VOFA 联调测试任务（默认关闭挂起，不影响正式业务时序）
 */
#include "task_test.h"
#include "task_init.h"

/* 浮点区间限幅 */
static float task_test_clamp(float value, float min_val, float max_val)
{
    float ret = value;

    if (ret < min_val)
        ret = min_val;
    else if (ret > max_val)
        ret = max_val;

    return ret;
}

/* 联调任务入口 */
void StartTestTask(void *argument)
{
    mod_vofa_ctx_t *vofa_ctx = mod_vofa_get_default_ctx();

    (void)argument;
    (void)task_test_clamp;
    (void)vofa_ctx;

    task_wait_init_done();

#if (TASK_TEST_STARTUP_ENABLE == 0U)
    (void)osThreadSuspend(osThreadGetId());
    for (;;)
        osDelay(osWaitForever);
#endif

    for (;;)
        osDelay(TASK_TEST_PERIOD_MS);
}
