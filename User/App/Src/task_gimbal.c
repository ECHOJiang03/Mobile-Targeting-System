/**
 * @file    task_gimbal.c
 * @brief   双轴打靶云台闭环控制任务实现（前馈补偿 + 分段位置 PID + 帧超时保护）
 */
#include "task_gimbal.h"
#include "task_chassis.h"
#include "task_init.h"
#include "mod_motor.h"
#include "mod_vofa.h"
#include "pid_pos.h"
#include "feedforward.h"
#include <math.h>
#include <string.h>

enum
{
    GIMBAL_AXIS_X = 0,
    GIMBAL_AXIS_Y = 1,
    GIMBAL_AXIS_COUNT = 2
};

typedef struct
{
    mod_stepper_ctx_t ctx;          /* 步进串口协议上下文 */
    uint8_t logic_id;               /* 协议逻辑轴 ID（1=X，2=Y） */
    uint8_t enabled;                /* 轴使能标志 */
    uint8_t bound;                  /* 串口通道绑定标志 */
    int32_t pos_pulse;              /* 任务层估计位置（pulse） */
    int32_t limit_abs;              /* 软件行程限位绝对值（pulse） */
    uint8_t dir_invert;             /* 机械方向反相标志 */

    pid_pos_t pos_pid;              /* 位置式 PID 控制器 */
    feedforward_t ff;               /* 底盘位移前馈补偿器 */
    float ff_out;                   /* 当前周期前馈输出（pulse/cycle） */

    uint32_t last_pulse_cmd;        /* 最近一次脉冲命令 */
    uint16_t last_speed_cmd;        /* 最近一次速度命令 */
    mod_stepper_dir_e last_dir_cmd; /* 最近一次方向命令 */
    uint8_t last_dir_valid;         /* 最近方向是否有效 */

    uint32_t cmd_ok_count;          /* 命令下发成功计数 */
    uint32_t cmd_drop_count;        /* 命令下发丢弃计数 */
} gimbal_axis_t;

static bool s_gimbal_ready = false;
static task_gimbal_state_t s_gimbal_state;
static gimbal_axis_t s_axes[GIMBAL_AXIS_COUNT];

/* 返回两个无符号整数中的较小值 */
static uint32_t min_u32(uint32_t a, uint32_t b)
{
    return (a < b) ? a : b;
}

/* 有符号 32 位区间限幅 */
static int32_t clamp_i32(int32_t val, int32_t min_val, int32_t max_val)
{
    int32_t ret = val;

    if (ret < min_val)
        ret = min_val;
    else if (ret > max_val)
        ret = max_val;

    return ret;
}

/* 根据逻辑轴 ID 查找对应的云台轴上下文 */
static gimbal_axis_t *gimbal_find_axis(uint8_t logic_id)
{
    gimbal_axis_t *found = NULL;

    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        if (s_axes[i].logic_id == logic_id)
        {
            found = &s_axes[i];
            break;
        }
    }

    return found;
}

/* 将每周期脉冲数换算为等效转速（rpm，向上取整并限幅） */
static uint16_t gimbal_pulse_to_rpm(uint32_t pulse)
{
    uint16_t ret = 0U;

    if (pulse > 0U)
    {
        uint64_t numerator = (uint64_t)pulse * 60000ULL;
        uint32_t denominator = (uint32_t)TASK_GIMBAL_PULSE_PER_REV * (uint32_t)TASK_GIMBAL_PERIOD_MS;
        uint32_t rpm = (uint32_t)((numerator + (uint64_t)denominator - 1ULL) / (uint64_t)denominator);

        if (rpm == 0U)
            rpm = 1U;
        if (rpm > TASK_GIMBAL_POS_MAX_RPM)
            rpm = TASK_GIMBAL_POS_MAX_RPM;

        ret = (uint16_t)rpm;
    }

    return ret;
}

/* 根据控制量符号和方向反相配置确定电机转向 */
static void gimbal_resolve_direction(const gimbal_axis_t *axis,
                                     float signed_val,
                                     mod_stepper_dir_e *dir_out,
                                     int32_t *sign_out)
{
    int32_t sign = (signed_val >= 0.0f) ? 1 : -1;

    if (axis->dir_invert != 0U)
        sign = -sign;

    *sign_out = sign;
    *dir_out = (sign > 0) ? MOD_STEPPER_DIR_CW : MOD_STEPPER_DIR_CCW;
}

/* 计算当前运动方向上距离软件限位的剩余可用脉冲数 */
static uint32_t gimbal_axis_remain_pulse(const gimbal_axis_t *axis, int32_t motion_sign)
{
    int32_t remain = (motion_sign > 0)
                         ? (axis->limit_abs - axis->pos_pulse)
                         : (axis->pos_pulse + axis->limit_abs);
    return (remain > 0) ? (uint32_t)remain : 0U;
}

/* 下发单轴停机命令并清理运动缓存 */
static uint8_t gimbal_axis_stop(gimbal_axis_t *axis)
{
    uint8_t ok = 0U;

    if ((axis != NULL) && (axis->bound != 0U))
    {
        if (axis->last_speed_cmd == 0U)
        {
            axis->last_pulse_cmd = 0U;
            axis->last_dir_valid = 0U;
            ok = 1U;
        }
        else if (mod_stepper_stop(&axis->ctx, false))
        {
            axis->last_speed_cmd = 0U;
            axis->last_pulse_cmd = 0U;
            axis->last_dir_valid = 0U;
            axis->cmd_ok_count++;
            ok = 1U;
        }
        else
            axis->cmd_drop_count++;
    }

    return ok;
}

/* 下发单轴相对位置脉冲命令 */
static uint8_t gimbal_axis_move_relative(gimbal_axis_t *axis,
                                         mod_stepper_dir_e dir_cmd,
                                         uint16_t speed_rpm,
                                         uint32_t pulse_cmd)
{
    uint8_t ok = 0U;

    if ((axis != NULL) && (axis->bound != 0U))
    {
        if (pulse_cmd == 0U)
            ok = gimbal_axis_stop(axis);
        else
        {
            uint16_t rpm = (speed_rpm > TASK_GIMBAL_POS_MAX_RPM) ? TASK_GIMBAL_POS_MAX_RPM : speed_rpm;

            if (mod_stepper_position(&axis->ctx, dir_cmd, rpm, 0U, pulse_cmd, false, false))
            {
                axis->last_speed_cmd = 0U;
                axis->last_pulse_cmd = pulse_cmd;
                axis->last_dir_valid = 0U;
                axis->cmd_ok_count++;
                ok = 1U;
            }
            else
                axis->cmd_drop_count++;
        }
    }

    return ok;
}

/* 复位双轴前馈补偿器 */
static void gimbal_reset_feedforward(void)
{
    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        feedforward_reset(&s_axes[i].ff);
        s_axes[i].ff_out = 0.0f;
    }
}

/* 读取底盘编码器累计位置并更新双轴前馈输出 */
static void gimbal_update_feedforward(void)
{
#if (TASK_GIMBAL_FEEDFORWARD_ENABLE != 0U)
    mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
    int64_t left_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_LEFT);
    int64_t right_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_RIGHT);

    s_axes[GIMBAL_AXIS_X].ff_out = feedforward_update_pos(&s_axes[GIMBAL_AXIS_X].ff, -left_pos);
    s_axes[GIMBAL_AXIS_Y].ff_out = feedforward_update_pos(&s_axes[GIMBAL_AXIS_Y].ff, (left_pos + right_pos) / 2);
#endif
}

/* 单轴视觉闭环控制：分段 PID + 前馈叠加 + 软限位保护 */
static void gimbal_axis_control(gimbal_axis_t *axis, int16_t err, uint8_t chassis_mode)
{
    if ((axis != NULL) && (axis->enabled != 0U) && (axis->bound != 0U))
    {
        bool use_ff = (chassis_mode == CHASSIS_MODE_STRAIGHT) && (TASK_GIMBAL_FEEDFORWARD_ENABLE != 0U);
        bool in_deadband = (!use_ff) &&
                           (err > -(int16_t)TASK_GIMBAL_ERR_DEADBAND) &&
                           (err < (int16_t)TASK_GIMBAL_ERR_DEADBAND);
        float pid_out;
        float cmd_out;

        if (in_deadband)
        {
            (void)gimbal_axis_stop(axis);
            PID_Pos_Reset(&axis->pos_pid);
        }
        else
        {
            /* 小误差区用纯比例抑制积分超调，大误差区切入位置式 PI */
            if ((err >= -(int16_t)TASK_GIMBAL_KP_ONLY_ERR_THRESH) &&
                (err <= (int16_t)TASK_GIMBAL_KP_ONLY_ERR_THRESH))
            {
                PID_Pos_Reset(&axis->pos_pid);
                pid_out = (float)err * TASK_GIMBAL_KP_ONLY_KP;
            }
            else
            {
                PID_Pos_SetTarget(&axis->pos_pid, (float)err);
                pid_out = PID_Pos_Compute(&axis->pos_pid, 0.0f);
            }

            cmd_out = use_ff
                          ? (pid_out + ((axis->logic_id == TASK_GIMBAL_AXIS_X_ID) ? axis->ff_out : 0.0f))
                          : pid_out;

            if (fabsf(cmd_out) < 0.5f)
                (void)gimbal_axis_stop(axis);
            else
            {
                mod_stepper_dir_e dir_cmd;
                int32_t motion_sign = 1;
                uint32_t remain;

                gimbal_resolve_direction(axis, use_ff ? cmd_out : (float)err, &dir_cmd, &motion_sign);
                remain = gimbal_axis_remain_pulse(axis, motion_sign);

                if (remain == 0U)
                    (void)gimbal_axis_stop(axis);
                else
                {
                    uint32_t pulse_cmd = (uint32_t)(fabsf(cmd_out) + 0.5f);
                    uint16_t speed_cmd;

                    pulse_cmd = min_u32((pulse_cmd == 0U) ? 1U : pulse_cmd, remain);
                    speed_cmd = gimbal_pulse_to_rpm(pulse_cmd);

                    if (gimbal_axis_move_relative(axis, dir_cmd, (speed_cmd == 0U) ? 1U : speed_cmd, pulse_cmd) != 0U)
                        axis->pos_pulse = clamp_i32(axis->pos_pulse + motion_sign * (int32_t)pulse_cmd,
                                                    -axis->limit_abs, axis->limit_abs);
                }
            }
        }
    }
}

/* 停止双轴运动并复位 PID 与前馈状态 */
static void gimbal_stop_all(void)
{
    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        if ((s_axes[i].enabled != 0U) && (s_axes[i].bound != 0U))
            (void)mod_stepper_stop(&s_axes[i].ctx, false);

        s_axes[i].last_speed_cmd = 0U;
        s_axes[i].last_pulse_cmd = 0U;
        s_axes[i].last_dir_valid = 0U;
        PID_Pos_Reset(&s_axes[i].pos_pid);
    }
    gimbal_reset_feedforward();
}

/* 从 K230 协议模块拉取最新视觉误差帧并记录时间戳 */
static bool gimbal_fetch_vision_frame(void)
{
    bool got = false;
    mod_k230_ctx_t *k230_ctx = mod_k230_get_default_ctx();
    mod_k230_frame_data_t frame;

    s_gimbal_state.k230_bound = mod_k230_is_bound(k230_ctx);
    if (s_gimbal_state.k230_bound && mod_k230_get_latest_frame(k230_ctx, &frame))
    {
        s_gimbal_state.motor1_id = frame.motor1_id;
        s_gimbal_state.err_x = frame.err1;
        s_gimbal_state.motor2_id = frame.motor2_id;
        s_gimbal_state.err_y = frame.err2;
        s_gimbal_state.last_frame_tick = frame.timestamp_ms;
        s_gimbal_state.frame_update_count++;
        got = true;
    }

    return got;
}

/* 上报视觉误差与 X 轴前馈输出到 VOFA 便于波形联调 */
static void gimbal_report_vofa(void)
{
#if (TASK_GIMBAL_VOFA_ENABLE != 0U)
    mod_vofa_ctx_t *vofa_ctx = mod_vofa_get_default_ctx();

    s_gimbal_state.vofa_bound = mod_vofa_is_bound(vofa_ctx);
    if (s_gimbal_state.vofa_bound)
    {
        float payload[3] = {
            (float)s_gimbal_state.err_x,
            (float)s_gimbal_state.err_y,
            s_axes[GIMBAL_AXIS_X].ff_out
        };
        (void)mod_vofa_send_float_ctx(vofa_ctx, TASK_GIMBAL_VOFA_TAG, payload, 3U);
    }
#else
    s_gimbal_state.vofa_bound = false;
#endif
}

/* 汇总双轴运行状态到对外只读快照 */
static void gimbal_publish_state(uint8_t chassis_mode, uint8_t chassis_state)
{
    s_gimbal_state.x_axis_bound = (s_axes[GIMBAL_AXIS_X].bound != 0U);
    s_gimbal_state.y_axis_bound = (s_axes[GIMBAL_AXIS_Y].bound != 0U);
    s_gimbal_state.chassis_mode = chassis_mode;
    s_gimbal_state.chassis_state = chassis_state;
    s_gimbal_state.x_pos_pulse = s_axes[GIMBAL_AXIS_X].pos_pulse;
    s_gimbal_state.y_pos_pulse = s_axes[GIMBAL_AXIS_Y].pos_pulse;
    s_gimbal_state.x_cmd_ok_count = s_axes[GIMBAL_AXIS_X].cmd_ok_count;
    s_gimbal_state.y_cmd_ok_count = s_axes[GIMBAL_AXIS_Y].cmd_ok_count;
    s_gimbal_state.x_cmd_drop_count = s_axes[GIMBAL_AXIS_X].cmd_drop_count;
    s_gimbal_state.y_cmd_drop_count = s_axes[GIMBAL_AXIS_Y].cmd_drop_count;
}

/* 初始化云台双轴参数、PID、前馈并绑定由 InitTask 注入的串口句柄 */
bool task_gimbal_init(UART_HandleTypeDef *x_huart, UART_HandleTypeDef *y_huart, osMutexId_t tx_mutex)
{
    UART_HandleTypeDef *uarts[GIMBAL_AXIS_COUNT] = {x_huart, y_huart};
    const uint8_t logic_ids[GIMBAL_AXIS_COUNT] = {TASK_GIMBAL_AXIS_X_ID, TASK_GIMBAL_AXIS_Y_ID};
    const uint8_t enables[GIMBAL_AXIS_COUNT] = {TASK_GIMBAL_ENABLE_X_AXIS, TASK_GIMBAL_ENABLE_Y_AXIS};
    const uint8_t addrs[GIMBAL_AXIS_COUNT] = {TASK_GIMBAL_X_DRIVER_ADDR, TASK_GIMBAL_Y_DRIVER_ADDR};
    const int32_t limits[GIMBAL_AXIS_COUNT] = {TASK_GIMBAL_X_LIMIT_PULSE, TASK_GIMBAL_Y_LIMIT_PULSE};
    const uint8_t inverts[GIMBAL_AXIS_COUNT] = {TASK_GIMBAL_X_DIR_INVERT, TASK_GIMBAL_Y_DIR_INVERT};
    const float ff_gains[GIMBAL_AXIS_COUNT] = {TASK_GIMBAL_FF_X_GAIN, TASK_GIMBAL_FF_Y_GAIN};
    bool all_ok = true;

    memset(&s_gimbal_state, 0, sizeof(s_gimbal_state));
    memset(s_axes, 0, sizeof(s_axes));

    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        s_axes[i].logic_id = logic_ids[i];
        s_axes[i].enabled = enables[i];
        s_axes[i].limit_abs = limits[i];
        s_axes[i].dir_invert = inverts[i];

        PID_Pos_Init(&s_axes[i].pos_pid, TASK_GIMBAL_POS_PID_KP, TASK_GIMBAL_POS_PID_KI,
                     TASK_GIMBAL_POS_PID_KD, TASK_GIMBAL_POS_PID_OUT_MAX_PULSE,
                     TASK_GIMBAL_POS_PID_INTEGRAL_MAX);

        feedforward_init(&s_axes[i].ff, ff_gains[i], TASK_GIMBAL_FF_MAX_PULSE, TASK_GIMBAL_FF_LPF_ALPHA);

        if ((s_axes[i].enabled != 0U) && (uarts[i] != NULL))
        {
            mod_stepper_bind_t bind = {
                .huart = uarts[i],
                .tx_mutex = tx_mutex,
                .driver_addr = addrs[i]
            };
            s_axes[i].bound = (uint8_t)mod_stepper_ctx_init(&s_axes[i].ctx, &bind);
            if (s_axes[i].bound == 0U)
                all_ok = false;
        }
    }

    s_gimbal_state.configured = all_ok;
    s_gimbal_ready = true;
    return all_ok;
}

/* 查询云台任务是否已完成通道准备 */
bool task_gimbal_is_ready(void)
{
    return s_gimbal_ready;
}

/* 获取云台只读运行状态快照 */
const task_gimbal_state_t *task_gimbal_get_state(void)
{
    return s_gimbal_ready ? &s_gimbal_state : NULL;
}

/* 云台闭环控制任务主循环（10 ms 绝对周期调度） */
void StartStepperTask(void *argument)
{
    uint8_t prev_enable = 0U;
    uint8_t prev_mode = CHASSIS_MODE_IDLE;
    uint32_t next_wake;

    (void)argument;

    task_wait_init_done();

#if (TASK_GIMBAL_STARTUP_ENABLE == 0U)
    (void)osThreadSuspend(osThreadGetId());
    for (;;)
        osDelay(osWaitForever);
#endif

    next_wake = osKernelGetTickCount();

    for (;;)
    {
        uint32_t now_tick = osKernelGetTickCount();
        uint8_t chassis_mode = task_chassis_get_mode();
        uint8_t chassis_state = task_chassis_get_state();
        uint8_t control_enable = (uint8_t)((chassis_state == CHASSIS_STATE_ON) &&
                                           ((chassis_mode == CHASSIS_MODE_STRAIGHT) ||
                                            (chassis_mode == CHASSIS_MODE_TRACK)));

        for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
            if (s_axes[i].bound != 0U)
                mod_stepper_process(&s_axes[i].ctx);

        if ((control_enable != 0U) && (prev_enable == 0U))
            gimbal_stop_all();

        if (control_enable != 0U)
        {
            if (chassis_mode != prev_mode)
                gimbal_reset_feedforward();

            if (chassis_mode == CHASSIS_MODE_STRAIGHT)
                gimbal_update_feedforward();

            if (gimbal_fetch_vision_frame())
            {
                gimbal_axis_t *axis1 = gimbal_find_axis(s_gimbal_state.motor1_id);
                gimbal_axis_t *axis2 = gimbal_find_axis(s_gimbal_state.motor2_id);

                if (axis1 != NULL)
                    gimbal_axis_control(axis1, s_gimbal_state.err_x, chassis_mode);
                if (axis2 != NULL)
                    gimbal_axis_control(axis2, s_gimbal_state.err_y, chassis_mode);
            }
            else if ((uint32_t)(now_tick - s_gimbal_state.last_frame_tick) >= TASK_GIMBAL_FRAME_TIMEOUT_MS)
                gimbal_stop_all();
        }
        else if (prev_enable != 0U)
            gimbal_stop_all();

        prev_mode = chassis_mode;
        prev_enable = control_enable;

        gimbal_publish_state(chassis_mode, chassis_state);
        gimbal_report_vofa();

        next_wake += TASK_GIMBAL_PERIOD_MS;
        (void)osDelayUntil(next_wake);
    }
}
