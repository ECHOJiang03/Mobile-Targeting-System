/**
 * @file    task_indicator.c
 * @brief   声光与激光指示任务实现（三色 LED 灯效、蜂鸣器仲裁与激光继电器）
 */
#include "task_indicator.h"
#include "task_chassis.h"
#include "task_init.h"
#include <stdint.h>

extern osSemaphoreId_t Sem_RedLEDHandle;

/* 触发一次按键声光短反馈（供按键任务调用） */
void task_indicator_trigger_beep(void)
{
    if (Sem_RedLEDHandle != NULL)
        (void)osSemaphoreRelease(Sem_RedLEDHandle);
}

/* 将毫秒时长换算为 RTOS tick（向上取整，至少 1 tick） */
static uint32_t indicator_ms_to_ticks(uint32_t duration_ms, uint32_t tick_freq)
{
    uint32_t freq = (tick_freq == 0U) ? 1000U : tick_freq;
    uint32_t ticks = (uint32_t)(((uint64_t)duration_ms * (uint64_t)freq + 999ULL) / 1000ULL);
    return (ticks == 0U) ? 1U : ticks;
}

/* 判断当前 tick 是否已到达目标时刻（支持 32 位回绕） */
static bool indicator_time_reached(uint32_t now_tick, uint32_t target_tick)
{
    return ((int32_t)(now_tick - target_tick) >= 0);
}

/* 关闭红绿状态指示灯 */
static void indicator_status_leds_off(mod_led_ctx_t *led_ctx)
{
    mod_led_off(led_ctx, LED_RED);
    mod_led_off(led_ctx, LED_GREEN);
}

/* 声光与激光指示任务主循环 */
void StartGpioTask(void *argument)
{
    uint32_t tick_freq;
    uint32_t key_flash_ticks;
    uint32_t key_beep_ticks;
    uint32_t green_blink_ticks;
    uint32_t red_blink_ticks;
    uint32_t buzzer_on_ticks;
    uint32_t buzzer_off_ticks;

    uint32_t key_flash_deadline = 0U;
    uint32_t key_beep_deadline = 0U;
    uint32_t green_toggle_tick = 0U;
    uint32_t red_toggle_tick = 0U;
    uint32_t buzzer_switch_tick = 0U;

    bool key_flash_active = false;
    bool key_beep_active = false;
    bool green_led_on = false;
    bool red_led_on = false;
    bool stop_buzzer_on = false;
    bool buzzer_output_on = false;
    bool laser_output_on = false;

    mod_led_ctx_t *led_ctx = mod_led_get_default_ctx();
    mod_relay_ctx_t *relay_ctx = mod_relay_get_default_ctx();

    (void)argument;

    task_wait_init_done();

#if (TASK_GPIO_STARTUP_ENABLE == 0U)
    (void)osThreadSuspend(osThreadGetId());
    for (;;)
        osDelay(osWaitForever);
#endif

    tick_freq = osKernelGetTickFreq();
    key_flash_ticks = indicator_ms_to_ticks(TASK_GPIO_KEY_FLASH_MS, tick_freq);
    key_beep_ticks = indicator_ms_to_ticks(TASK_GPIO_KEY_BEEP_MS, tick_freq);
    green_blink_ticks = indicator_ms_to_ticks(TASK_GPIO_ON_GREEN_BLINK_MS, tick_freq);
    red_blink_ticks = indicator_ms_to_ticks(TASK_GPIO_STOP_RED_BLINK_MS, tick_freq);
    buzzer_on_ticks = indicator_ms_to_ticks(TASK_GPIO_STOP_BUZZER_ON_MS, tick_freq);
    buzzer_off_ticks = indicator_ms_to_ticks(TASK_GPIO_STOP_BUZZER_OFF_MS, tick_freq);

    indicator_status_leds_off(led_ctx);
    mod_led_off(led_ctx, LED_YELLOW);
    mod_relay_off(relay_ctx, RELAY_BUZZER);
    mod_relay_off(relay_ctx, RELAY_LASER);

    for (;;)
    {
        uint32_t now_tick = osKernelGetTickCount();
        uint8_t run_state = task_chassis_get_state();

        /* 消费按键反馈信号，触发黄灯短闪与蜂鸣短鸣 */
        if (osSemaphoreAcquire(Sem_RedLEDHandle, 0U) == osOK)
        {
            key_flash_active = true;
            key_flash_deadline = now_tick + key_flash_ticks;
            mod_led_on(led_ctx, LED_YELLOW);

            key_beep_active = true;
            key_beep_deadline = now_tick + key_beep_ticks;
        }

        /* 激光继电器仅在底盘 ON 运行态吸合 */
        if ((run_state == CHASSIS_STATE_ON) && !laser_output_on)
        {
            laser_output_on = true;
            mod_relay_on(relay_ctx, RELAY_LASER);
        }
        else if ((run_state != CHASSIS_STATE_ON) && laser_output_on)
        {
            laser_output_on = false;
            mod_relay_off(relay_ctx, RELAY_LASER);
        }

        /* 按底盘运行态驱动绿灯/红灯闪烁及保护停机蜂鸣节奏 */
        if (run_state == CHASSIS_STATE_ON)
        {
            if (red_led_on)
            {
                red_led_on = false;
                mod_led_off(led_ctx, LED_RED);
            }
            stop_buzzer_on = false;

            if (green_toggle_tick == 0U)
                green_toggle_tick = now_tick + green_blink_ticks;
            if (indicator_time_reached(now_tick, green_toggle_tick))
            {
                green_led_on = !green_led_on;
                if (green_led_on)
                    mod_led_on(led_ctx, LED_GREEN);
                else
                    mod_led_off(led_ctx, LED_GREEN);

                green_toggle_tick += green_blink_ticks;
                while (indicator_time_reached(now_tick, green_toggle_tick))
                    green_toggle_tick += green_blink_ticks;
            }

            red_toggle_tick = 0U;
            buzzer_switch_tick = 0U;
        }
        else if (run_state == CHASSIS_STATE_STOP)
        {
            if (green_led_on)
            {
                green_led_on = false;
                mod_led_off(led_ctx, LED_GREEN);
            }

            if (red_toggle_tick == 0U)
                red_toggle_tick = now_tick + red_blink_ticks;
            if (indicator_time_reached(now_tick, red_toggle_tick))
            {
                red_led_on = !red_led_on;
                if (red_led_on)
                    mod_led_on(led_ctx, LED_RED);
                else
                    mod_led_off(led_ctx, LED_RED);

                red_toggle_tick += red_blink_ticks;
                while (indicator_time_reached(now_tick, red_toggle_tick))
                    red_toggle_tick += red_blink_ticks;
            }

            if (buzzer_switch_tick == 0U)
            {
                stop_buzzer_on = true;
                buzzer_switch_tick = now_tick + buzzer_on_ticks;
            }
            else if (indicator_time_reached(now_tick, buzzer_switch_tick))
            {
                uint32_t step;
                stop_buzzer_on = !stop_buzzer_on;
                step = stop_buzzer_on ? buzzer_on_ticks : buzzer_off_ticks;
                buzzer_switch_tick += step;
                while (indicator_time_reached(now_tick, buzzer_switch_tick))
                    buzzer_switch_tick += step;
            }

            green_toggle_tick = 0U;
        }
        else
        {
            indicator_status_leds_off(led_ctx);
            green_led_on = false;
            red_led_on = false;
            stop_buzzer_on = false;
            green_toggle_tick = 0U;
            red_toggle_tick = 0U;
            buzzer_switch_tick = 0U;
        }

        if (key_flash_active && indicator_time_reached(now_tick, key_flash_deadline))
        {
            key_flash_active = false;
            mod_led_off(led_ctx, LED_YELLOW);
        }

        if (key_beep_active && indicator_time_reached(now_tick, key_beep_deadline))
            key_beep_active = false;

        /* 蜂鸣器输出仲裁：STOP 告警节奏 OR 按键短鸣 */
        if (!buzzer_output_on && (stop_buzzer_on || key_beep_active))
        {
            buzzer_output_on = true;
            mod_relay_on(relay_ctx, RELAY_BUZZER);
        }
        else if (buzzer_output_on && !stop_buzzer_on && !key_beep_active)
        {
            buzzer_output_on = false;
            mod_relay_off(relay_ctx, RELAY_BUZZER);
        }

        osDelay(TASK_GPIO_PERIOD_MS);
    }
}
