/**
 * @file    task_chassis.c
 * @brief   底盘运动控制任务实现（osMessageQueue 命令消费 + 四态状态机 + 双环闭环）
 */
#include "task_chassis.h"
#include "task_init.h"
#include "mod_vofa.h"
#include <stddef.h>

#define CHASSIS_CMD_QUEUE_DEPTH      (8U)
#define CHASSIS_GRAY_STOP_COUNT      (3U)
#define CHASSIS_STARTUP_DELAY_MS     (3000U)
#define CHASSIS_STRAIGHT_GUARD_MS    (1000U)

typedef struct
{
    pid_pos_t pos_pid;
    pid_inc_t left_speed_pid;
    pid_inc_t right_speed_pid;
    uint8_t gray_streak;
    uint8_t guard_armed;
    uint32_t guard_deadline;
    float last_valid_weight;
    uint8_t has_valid_weight;
} chassis_ctrl_t;

static volatile uint8_t s_chassis_mode = CHASSIS_MODE_IDLE;
static volatile uint8_t s_chassis_state = CHASSIS_STATE_OFF;
static osMessageQueueId_t s_cmd_queue = NULL;

static float clamp_float(float val, float min_val, float max_val)
{
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

static int16_t duty_float_to_cmd(float duty_f)
{
    float limited = clamp_float(duty_f, -(float)MOD_MOTOR_DUTY_MAX, (float)MOD_MOTOR_DUTY_MAX);
    return (int16_t)((limited >= 0.0f) ? (limited + 0.5f) : (limited - 0.5f));
}

static void chassis_stop_motors(void)
{
    mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
    mod_motor_set_duty(motor_ctx, MOD_MOTOR_LEFT, 0);
    mod_motor_set_duty(motor_ctx, MOD_MOTOR_RIGHT, 0);
}

static void chassis_reset_runtime(chassis_ctrl_t *ctrl)
{
    ctrl->gray_streak = 0U;
    ctrl->guard_armed = 0U;
    ctrl->guard_deadline = 0U;
    ctrl->last_valid_weight = 0.0f;
    ctrl->has_valid_weight = 0U;

    PID_Pos_Reset(&ctrl->pos_pid);
    PID_Inc_Reset(&ctrl->left_speed_pid);
    PID_Inc_Reset(&ctrl->right_speed_pid);
    PID_Pos_SetTarget(&ctrl->pos_pid, MOTOR_TARGET_ERROR);
}

static void chassis_set_state(chassis_ctrl_t *ctrl, uint8_t next_state)
{
    s_chassis_state = next_state;
    if (next_state == CHASSIS_STATE_STOP)
    {
        s_chassis_mode = CHASSIS_MODE_IDLE;
    }
    chassis_stop_motors();
    chassis_reset_runtime(ctrl);
}

static uint32_t ms_to_ticks(uint32_t duration_ms, uint32_t tick_freq)
{
    uint32_t ticks;
    if (tick_freq == 0U)
    {
        tick_freq = 1000U;
    }
    ticks = (uint32_t)(((uint64_t)duration_ms * (uint64_t)tick_freq + 999ULL) / 1000ULL);
    return (ticks == 0U) ? 1U : ticks;
}

static bool time_reached(uint32_t now_tick, uint32_t target_tick)
{
    return ((int32_t)(now_tick - target_tick) >= 0);
}

static bool chassis_detect_black_line(void)
{
    uint8_t states[MOD_SENSOR_CHANNEL_NUM];
    mod_sensor_ctx_t *gray_ctx = mod_sensor_get_default_ctx();

    if (!mod_sensor_get_states(gray_ctx, states, MOD_SENSOR_CHANNEL_NUM))
    {
        return false;
    }

    for (uint8_t i = 0U; i < MOD_SENSOR_CHANNEL_NUM; i++)
    {
        if (states[i] != 0U)
        {
            return true;
        }
    }
    return false;
}

static void chassis_apply_wheel_speeds(chassis_ctrl_t *ctrl, float left_target, float right_target)
{
    mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
    float left_fb = (float)mod_motor_get_speed(motor_ctx, MOD_MOTOR_LEFT);
    float right_fb = (float)mod_motor_get_speed(motor_ctx, MOD_MOTOR_RIGHT);
    float left_duty;
    float right_duty;

    PID_Inc_SetTarget(&ctrl->left_speed_pid, left_target);
    PID_Inc_SetTarget(&ctrl->right_speed_pid, right_target);
    left_duty = PID_Inc_Compute(&ctrl->left_speed_pid, left_fb);
    right_duty = PID_Inc_Compute(&ctrl->right_speed_pid, right_fb);

    mod_motor_set_duty(motor_ctx, MOD_MOTOR_LEFT, duty_float_to_cmd(left_duty));
    mod_motor_set_duty(motor_ctx, MOD_MOTOR_RIGHT, duty_float_to_cmd(right_duty));
}

static void chassis_run_straight(chassis_ctrl_t *ctrl, bool guard_active)
{
    mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
    int64_t left_pos;
    int64_t right_pos;
    float diff_ratio;

    if (guard_active)
    {
        ctrl->gray_streak = 0U;
    }
    else
    {
        if (chassis_detect_black_line())
        {
            if (ctrl->gray_streak < 255U)
            {
                ctrl->gray_streak++;
            }
        }
        else
        {
            ctrl->gray_streak = 0U;
        }

        if (ctrl->gray_streak >= CHASSIS_GRAY_STOP_COUNT)
        {
            chassis_set_state(ctrl, CHASSIS_STATE_STOP);
            return;
        }
    }

    left_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_LEFT);
    right_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_RIGHT);

    diff_ratio = PID_Pos_Compute(&ctrl->pos_pid, -(float)(left_pos - right_pos));
    diff_ratio = clamp_float(diff_ratio, -MOTOR_POS_OUTPUT_MAX, MOTOR_POS_OUTPUT_MAX);

    chassis_apply_wheel_speeds(ctrl,
                               (float)MOTOR_TARGET_SPEED * (1.0f - diff_ratio),
                               (float)MOTOR_TARGET_SPEED * (1.0f + diff_ratio));
}

static void chassis_run_track(chassis_ctrl_t *ctrl)
{
    mod_sensor_ctx_t *gray_ctx = mod_sensor_get_default_ctx();
    float weight = 0.0f;
    float correction;

    if (chassis_detect_black_line())
    {
        weight = mod_sensor_get_weight(gray_ctx);
        ctrl->last_valid_weight = weight;
        ctrl->has_valid_weight = 1U;
    }
    else if (ctrl->has_valid_weight != 0U)
    {
        weight = ctrl->last_valid_weight;
    }

    correction = clamp_float(weight, -MOTOR_POS_OUTPUT_MAX, MOTOR_POS_OUTPUT_MAX);
    chassis_apply_wheel_speeds(ctrl,
                               (float)MOTOR_TARGET_SPEED * (1.0f - correction),
                               (float)MOTOR_TARGET_SPEED * (1.0f + correction));
}

static void chassis_process_commands(chassis_ctrl_t *ctrl, uint32_t now_tick, uint32_t *prepare_start_tick)
{
    uint8_t raw_cmd;

    if (s_cmd_queue == NULL)
    {
        return;
    }

    while (osMessageQueueGet(s_cmd_queue, &raw_cmd, NULL, 0U) == osOK)
    {
        switch ((chassis_cmd_e)raw_cmd)
        {
        case CHASSIS_CMD_RESET:
            s_chassis_mode = CHASSIS_MODE_IDLE;
            chassis_set_state(ctrl, CHASSIS_STATE_OFF);
            *prepare_start_tick = 0U;
            (void)osMessageQueueReset(s_cmd_queue);
            return;

        case CHASSIS_CMD_MODE_NEXT:
            s_chassis_mode = (uint8_t)((s_chassis_mode + 1U) % CHASSIS_MODE_COUNT);
            chassis_set_state(ctrl, CHASSIS_STATE_OFF);
            break;

        case CHASSIS_CMD_TOGGLE_RUN:
            if ((s_chassis_state == CHASSIS_STATE_OFF) && (s_chassis_mode != CHASSIS_MODE_IDLE))
            {
                chassis_set_state(ctrl, CHASSIS_STATE_PREPARE);
                *prepare_start_tick = now_tick;
            }
            else if ((s_chassis_state == CHASSIS_STATE_PREPARE) || (s_chassis_state == CHASSIS_STATE_ON))
            {
                chassis_set_state(ctrl, CHASSIS_STATE_OFF);
            }
            break;

        default:
            break;
        }
    }
}

static void chassis_report_vofa(const chassis_ctrl_t *ctrl)
{
#if (TASK_CHASSIS_VOFA_ENABLE != 0U)
    mod_vofa_ctx_t *vofa_ctx = mod_vofa_get_default_ctx();
    float payload[4];

    if (!mod_vofa_is_bound(vofa_ctx))
    {
        return;
    }

    payload[0] = (float)s_chassis_mode;
    payload[1] = (float)s_chassis_state;
    payload[2] = (float)ctrl->gray_streak;
    payload[3] = ctrl->last_valid_weight;
    (void)mod_vofa_send_float_ctx(vofa_ctx, TASK_CHASSIS_VOFA_TAG, payload, 4U);
#else
    (void)ctrl;
#endif
}

void task_chassis_init(void)
{
    if (s_cmd_queue == NULL)
    {
        s_cmd_queue = osMessageQueueNew(CHASSIS_CMD_QUEUE_DEPTH, sizeof(uint8_t), NULL);
    }
}

bool task_chassis_post_cmd(chassis_cmd_e cmd)
{
    uint8_t raw = (uint8_t)cmd;
    if (s_cmd_queue == NULL)
    {
        return false;
    }
    return (osMessageQueuePut(s_cmd_queue, &raw, 0U, 0U) == osOK);
}

uint8_t task_chassis_get_mode(void)
{
    return s_chassis_mode;
}

uint8_t task_chassis_get_state(void)
{
    return s_chassis_state;
}

bool task_chassis_is_running(void)
{
    return (s_chassis_state == CHASSIS_STATE_ON);
}

void StartDccTask(void *argument)
{
    chassis_ctrl_t ctrl;
    uint32_t tick_freq;
    uint32_t prepare_ticks;
    uint32_t guard_ticks;
    uint32_t prepare_start_tick = 0U;
    uint32_t next_wake;

    (void)argument;

    task_wait_init_done();

#if (TASK_CHASSIS_STARTUP_ENABLE == 0U)
    (void)osThreadSuspend(osThreadGetId());
    for (;;)
    {
        osDelay(osWaitForever);
    }
#endif

    PID_Pos_Init(&ctrl.pos_pid,
                 MOTOR_POS_KP,
                 MOTOR_POS_KI,
                 MOTOR_POS_KD,
                 MOTOR_POS_OUTPUT_MAX,
                 MOTOR_POS_INTEGRAL_MAX);
    PID_Inc_Init(&ctrl.left_speed_pid,
                 MOTOR_SPEED_KP,
                 MOTOR_SPEED_KI,
                 MOTOR_SPEED_KD,
                 (float)MOD_MOTOR_DUTY_MAX);
    PID_Inc_Init(&ctrl.right_speed_pid,
                 MOTOR_SPEED_KP,
                 MOTOR_SPEED_KI,
                 MOTOR_SPEED_KD,
                 (float)MOD_MOTOR_DUTY_MAX);

    tick_freq = osKernelGetTickFreq();
    prepare_ticks = ms_to_ticks(TASK_CHASSIS_PREPARE_MS, tick_freq);
    guard_ticks = ms_to_ticks(CHASSIS_STRAIGHT_GUARD_MS, tick_freq);

    osDelay(CHASSIS_STARTUP_DELAY_MS);
    chassis_set_state(&ctrl, CHASSIS_STATE_OFF);
    next_wake = osKernelGetTickCount();

    for (;;)
    {
        uint32_t now_tick = osKernelGetTickCount();

        chassis_process_commands(&ctrl, now_tick, &prepare_start_tick);

        if ((s_chassis_state == CHASSIS_STATE_PREPARE) &&
            ((uint32_t)(now_tick - prepare_start_tick) >= prepare_ticks))
        {
            chassis_set_state(&ctrl, CHASSIS_STATE_ON);
        }

        mod_motor_tick(mod_motor_get_default_ctx());

        if (s_chassis_state == CHASSIS_STATE_ON)
        {
            if (s_chassis_mode == CHASSIS_MODE_STRAIGHT)
            {
                bool guard_active = false;
                if (ctrl.guard_armed == 0U)
                {
                    ctrl.guard_armed = 1U;
                    ctrl.guard_deadline = now_tick + guard_ticks;
                }
                if (!time_reached(now_tick, ctrl.guard_deadline))
                {
                    guard_active = true;
                }
                chassis_run_straight(&ctrl, guard_active);
                ctrl.last_valid_weight = 0.0f;
                ctrl.has_valid_weight = 0U;
            }
            else if (s_chassis_mode == CHASSIS_MODE_TRACK)
            {
                ctrl.gray_streak = 0U;
                ctrl.guard_armed = 0U;
                chassis_run_track(&ctrl);
            }
            else
            {
                chassis_set_state(&ctrl, CHASSIS_STATE_OFF);
            }

            chassis_report_vofa(&ctrl);
        }
        else
        {
            chassis_stop_motors();
        }

        next_wake += TASK_CHASSIS_PERIOD_MS;
        (void)osDelayUntil(next_wake);
    }
}
