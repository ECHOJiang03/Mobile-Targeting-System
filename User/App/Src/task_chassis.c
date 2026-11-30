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
    pid_pos_t pos_pid;        /* 直线模式外环：左右轮位置差 PID */
    pid_inc_t left_speed_pid; /* 左轮速度内环：增量式 PID */
    pid_inc_t right_speed_pid;/* 右轮速度内环：增量式 PID */
    uint8_t gray_streak;      /* 直线模式连续检测到黑线的次数 */
    uint8_t guard_armed;      /* 直线启动保护窗激活标志 */
    uint32_t guard_deadline;  /* 直线启动保护窗截止 tick */
    float last_valid_weight;  /* 循迹模式最近一次有效灰度权重 */
    uint8_t has_valid_weight; /* 循迹权重缓存是否有效 */
} chassis_ctrl_t;

static volatile uint8_t s_chassis_mode = CHASSIS_MODE_IDLE;
static volatile uint8_t s_chassis_state = CHASSIS_STATE_OFF;
static osMessageQueueId_t s_cmd_queue = NULL;

/* 浮点区间限幅 */
static float clamp_float(float val, float min_val, float max_val)
{
    float ret = val;

    if (ret < min_val)
        ret = min_val;
    else if (ret > max_val)
        ret = max_val;

    return ret;
}

/* 将浮点占空比限幅并四舍五入为整型电机命令 */
static int16_t duty_float_to_cmd(float duty_f)
{
    float limited = clamp_float(duty_f, -(float)MOD_MOTOR_DUTY_MAX, (float)MOD_MOTOR_DUTY_MAX);
    return (int16_t)((limited >= 0.0f) ? (limited + 0.5f) : (limited - 0.5f));
}

/* 立即将左右直流电机占空比清零 */
static void chassis_stop_motors(void)
{
    mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
    mod_motor_set_duty(motor_ctx, MOD_MOTOR_LEFT, 0);
    mod_motor_set_duty(motor_ctx, MOD_MOTOR_RIGHT, 0);
}

/* 复位底盘控制运行时状态与三路 PID 积分缓存 */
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

/* 统一状态迁移入口：每次切态先安全停机并清零控制缓存 */
static void chassis_set_state(chassis_ctrl_t *ctrl, uint8_t next_state)
{
    s_chassis_state = next_state;
    if (next_state == CHASSIS_STATE_STOP)
        s_chassis_mode = CHASSIS_MODE_IDLE;

    chassis_stop_motors();
    chassis_reset_runtime(ctrl);
}

/* 将毫秒时长换算为 RTOS tick（向上取整，至少 1 tick） */
static uint32_t ms_to_ticks(uint32_t duration_ms, uint32_t tick_freq)
{
    uint32_t freq = (tick_freq == 0U) ? 1000U : tick_freq;
    uint32_t ticks = (uint32_t)(((uint64_t)duration_ms * (uint64_t)freq + 999ULL) / 1000ULL);
    return (ticks == 0U) ? 1U : ticks;
}

/* 判断当前 tick 是否已到达目标时刻（兼容 32 位回绕） */
static bool time_reached(uint32_t now_tick, uint32_t target_tick)
{
    return ((int32_t)(now_tick - target_tick) >= 0);
}

/* 检测 12 路灰度传感器中是否任意一路触发黑线 */
static bool chassis_detect_black_line(void)
{
    bool detected = false;
    uint8_t states[MOD_GRAYSCALE_CHANNEL_NUM];
    mod_grayscale_ctx_t *gray_ctx = mod_grayscale_get_default_ctx();

    if (mod_grayscale_get_states(gray_ctx, states, MOD_GRAYSCALE_CHANNEL_NUM))
    {
        for (uint8_t i = 0U; i < MOD_GRAYSCALE_CHANNEL_NUM; i++)
        {
            if (states[i] != 0U)
            {
                detected = true;
                break;
            }
        }
    }

    return detected;
}

/* 执行左右轮速度内环 PID 并下发 PWM 占空比 */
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

/* 直线模式：位置差外环 + 双轮速度内环 + 终点黑线保护停机 */
static void chassis_run_straight(chassis_ctrl_t *ctrl, bool guard_active)
{
    bool stop_triggered = false;

    if (guard_active)
        ctrl->gray_streak = 0U;
    else
    {
        if (chassis_detect_black_line())
        {
            if (ctrl->gray_streak < 255U)
                ctrl->gray_streak++;
        }
        else
            ctrl->gray_streak = 0U;

        if (ctrl->gray_streak >= CHASSIS_GRAY_STOP_COUNT)
        {
            chassis_set_state(ctrl, CHASSIS_STATE_STOP);
            stop_triggered = true;
        }
    }

    if (!stop_triggered)
    {
        mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
        int64_t left_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_LEFT);
        int64_t right_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_RIGHT);
        float diff_ratio = PID_Pos_Compute(&ctrl->pos_pid, -(float)(left_pos - right_pos));

        diff_ratio = clamp_float(diff_ratio, -MOTOR_POS_OUTPUT_MAX, MOTOR_POS_OUTPUT_MAX);
        chassis_apply_wheel_speeds(ctrl,
                                   (float)MOTOR_TARGET_SPEED * (1.0f - diff_ratio),
                                   (float)MOTOR_TARGET_SPEED * (1.0f + diff_ratio));
    }
}

/* 循迹模式：12 路加权灰度偏差 -> 差速目标 -> 双轮速度内环 */
static void chassis_run_track(chassis_ctrl_t *ctrl)
{
    mod_grayscale_ctx_t *gray_ctx = mod_grayscale_get_default_ctx();
    float weight = 0.0f;
    float correction;

    if (chassis_detect_black_line())
    {
        weight = mod_grayscale_get_weight(gray_ctx);
        ctrl->last_valid_weight = weight;
        ctrl->has_valid_weight = 1U;
    }
    else if (ctrl->has_valid_weight != 0U)
        weight = ctrl->last_valid_weight;

    correction = clamp_float(weight, -MOTOR_POS_OUTPUT_MAX, MOTOR_POS_OUTPUT_MAX);
    chassis_apply_wheel_speeds(ctrl,
                               (float)MOTOR_TARGET_SPEED * (1.0f - correction),
                               (float)MOTOR_TARGET_SPEED * (1.0f + correction));
}

/* 从命令队列消费全部待处理控制命令并驱动状态机迁移 */
static void chassis_process_commands(chassis_ctrl_t *ctrl, uint32_t now_tick, uint32_t *prepare_start_tick)
{
    if (s_cmd_queue != NULL)
    {
        uint8_t raw_cmd;
        bool stop_poll = false;

        while (!stop_poll && (osMessageQueueGet(s_cmd_queue, &raw_cmd, NULL, 0U) == osOK))
        {
            switch ((chassis_cmd_e)raw_cmd)
            {
            case CHASSIS_CMD_RESET:
                s_chassis_mode = CHASSIS_MODE_IDLE;
                chassis_set_state(ctrl, CHASSIS_STATE_OFF);
                *prepare_start_tick = 0U;
                (void)osMessageQueueReset(s_cmd_queue);
                stop_poll = true;
                break;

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
                    chassis_set_state(ctrl, CHASSIS_STATE_OFF);
                break;

            default:
                break;
            }
        }
    }
}

/* 可选向 VOFA 上报底盘运行状态波形 */
static void chassis_report_vofa(const chassis_ctrl_t *ctrl)
{
#if (TASK_CHASSIS_VOFA_ENABLE != 0U)
    mod_vofa_ctx_t *vofa_ctx = mod_vofa_get_default_ctx();

    if (mod_vofa_is_bound(vofa_ctx))
    {
        float payload[4] = {
            (float)s_chassis_mode,
            (float)s_chassis_state,
            (float)ctrl->gray_streak,
            ctrl->last_valid_weight
        };
        (void)mod_vofa_send_float_ctx(vofa_ctx, TASK_CHASSIS_VOFA_TAG, payload, 4U);
    }
#else
    (void)ctrl;
#endif
}

/* 创建底盘控制命令消息队列（由 InitTask 调用） */
void task_chassis_init(void)
{
    if (s_cmd_queue == NULL)
        s_cmd_queue = osMessageQueueNew(CHASSIS_CMD_QUEUE_DEPTH, sizeof(uint8_t), NULL);
}

/* 向底盘任务异步投递控制命令 */
bool task_chassis_post_cmd(chassis_cmd_e cmd)
{
    bool ok = false;

    if (s_cmd_queue != NULL)
    {
        uint8_t raw = (uint8_t)cmd;
        ok = (osMessageQueuePut(s_cmd_queue, &raw, 0U, 0U) == osOK);
    }

    return ok;
}

/* 查询当前底盘模式 */
uint8_t task_chassis_get_mode(void)
{
    return s_chassis_mode;
}

/* 查询当前底盘运行状态 */
uint8_t task_chassis_get_state(void)
{
    return s_chassis_state;
}

/* 查询底盘是否处于 ON 运行态 */
bool task_chassis_is_running(void)
{
    return (s_chassis_state == CHASSIS_STATE_ON);
}

/* 底盘控制任务主循环（20 ms 绝对周期调度） */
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
        osDelay(osWaitForever);
#endif

    PID_Pos_Init(&ctrl.pos_pid, MOTOR_POS_KP, MOTOR_POS_KI, MOTOR_POS_KD,
                 MOTOR_POS_OUTPUT_MAX, MOTOR_POS_INTEGRAL_MAX);
    PID_Inc_Init(&ctrl.left_speed_pid, MOTOR_SPEED_KP, MOTOR_SPEED_KI, MOTOR_SPEED_KD,
                 (float)MOD_MOTOR_DUTY_MAX);
    PID_Inc_Init(&ctrl.right_speed_pid, MOTOR_SPEED_KP, MOTOR_SPEED_KI, MOTOR_SPEED_KD,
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
            chassis_set_state(&ctrl, CHASSIS_STATE_ON);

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
                    guard_active = true;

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
                chassis_set_state(&ctrl, CHASSIS_STATE_OFF);

            chassis_report_vofa(&ctrl);
        }
        else
            chassis_stop_motors();

        next_wake += TASK_CHASSIS_PERIOD_MS;
        (void)osDelayUntil(next_wake);
    }
}
