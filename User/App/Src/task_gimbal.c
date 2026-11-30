/**
 * @file    task_gimbal.c
 * @brief   双轴打靶云台闭环控制任务实现
 *
 * 控制策略：
 * - 10 ms 绝对周期调度（osDelayUntil），保证采样与控制时基稳定；
 * - 视觉误差分段处理：小误差区纯比例微调，大误差区位置式 PI（带抗饱和）；
 * - 直线移动模式下引入底盘编码器差分前馈（经一阶低通平滑）叠加至 X 轴；
 * - 内置双轴软限位与连续丢帧保护停机。
 */
#include "task_gimbal.h"
#include "task_chassis.h"
#include "task_init.h"
#include "mod_motor.h"
#include "mod_vofa.h"
#include "pid_pos.h"
#include "feedforward.h"
#include "usart.h"
#include <math.h>
#include <string.h>

extern osMutexId_t PcMutexHandle;

enum
{
    GIMBAL_AXIS_X = 0,
    GIMBAL_AXIS_Y = 1,
    GIMBAL_AXIS_COUNT = 2
};

typedef struct
{
    mod_stepper_ctx_t ctx;
    uint8_t logic_id;
    uint8_t enabled;
    uint8_t bound;
    int32_t pos_pulse;
    int32_t limit_abs;
    uint8_t dir_invert;

    pid_pos_t pos_pid;
    feedforward_t ff;
    float ff_out;

    uint32_t last_pulse_cmd;
    uint16_t last_speed_cmd;
    mod_stepper_dir_e last_dir_cmd;
    uint8_t last_dir_valid;

    uint32_t cmd_ok_count;
    uint32_t cmd_drop_count;
} gimbal_axis_t;

static bool s_gimbal_ready = false;
static task_stepper_state_t s_gimbal_state;
static gimbal_axis_t s_axes[GIMBAL_AXIS_COUNT];

static uint32_t min_u32(uint32_t a, uint32_t b)
{
    return (a < b) ? a : b;
}

static int32_t clamp_i32(int32_t val, int32_t min_val, int32_t max_val)
{
    if (val < min_val)
    {
        return min_val;
    }
    if (val > max_val)
    {
        return max_val;
    }
    return val;
}

static gimbal_axis_t *gimbal_find_axis(uint8_t logic_id)
{
    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        if (s_axes[i].logic_id == logic_id)
        {
            return &s_axes[i];
        }
    }
    return NULL;
}

/* 将每周期脉冲数换算为等效转速（rpm），向上取整避免小脉冲量化为 0 */
static uint16_t gimbal_pulse_to_rpm(uint32_t pulse)
{
    uint64_t numerator;
    uint32_t denominator;
    uint32_t rpm;

    if (pulse == 0U)
    {
        return 0U;
    }

    numerator = (uint64_t)pulse * 60000ULL;
    denominator = (uint32_t)TASK_STEPPER_PULSE_PER_REV * (uint32_t)TASK_STEPPER_PERIOD_MS;
    rpm = (uint32_t)((numerator + (uint64_t)denominator - 1ULL) / (uint64_t)denominator);

    if (rpm == 0U)
    {
        rpm = 1U;
    }
    if (rpm > TASK_STEPPER_POS_MAX_RPM)
    {
        rpm = TASK_STEPPER_POS_MAX_RPM;
    }
    return (uint16_t)rpm;
}

static uint32_t gimbal_rpm_to_cycle_pulse(uint16_t rpm)
{
    uint64_t numerator;
    uint32_t pulse;

    if (rpm == 0U)
    {
        return 0U;
    }

    numerator = (uint64_t)rpm * (uint64_t)TASK_STEPPER_PULSE_PER_REV * (uint64_t)TASK_STEPPER_PERIOD_MS;
    pulse = (uint32_t)((numerator + 30000ULL) / 60000ULL);
    return (pulse == 0U) ? 1U : pulse;
}

static void gimbal_resolve_direction(const gimbal_axis_t *axis,
                                     float signed_val,
                                     mod_stepper_dir_e *dir_out,
                                     int32_t *sign_out)
{
    int32_t sign = (signed_val >= 0.0f) ? 1 : -1;

    if (axis->dir_invert != 0U)
    {
        sign = -sign;
    }

    *sign_out = sign;
    *dir_out = (sign > 0) ? MOD_STEPPER_DIR_CW : MOD_STEPPER_DIR_CCW;
}

static uint32_t gimbal_axis_remain_pulse(const gimbal_axis_t *axis, int32_t motion_sign)
{
    int32_t remain = (motion_sign > 0)
                         ? (axis->limit_abs - axis->pos_pulse)
                         : (axis->pos_pulse + axis->limit_abs);
    return (remain > 0) ? (uint32_t)remain : 0U;
}

static uint8_t gimbal_axis_stop(gimbal_axis_t *axis)
{
    if ((axis == NULL) || (axis->bound == 0U))
    {
        return 0U;
    }

    if (axis->last_speed_cmd == 0U)
    {
        axis->last_pulse_cmd = 0U;
        axis->last_dir_valid = 0U;
        return 1U;
    }

    if (!mod_stepper_stop(&axis->ctx, false))
    {
        axis->cmd_drop_count++;
        return 0U;
    }

    axis->last_speed_cmd = 0U;
    axis->last_pulse_cmd = 0U;
    axis->last_dir_valid = 0U;
    axis->cmd_ok_count++;
    return 1U;
}

static uint8_t gimbal_axis_move_relative(gimbal_axis_t *axis,
                                         mod_stepper_dir_e dir_cmd,
                                         uint16_t speed_rpm,
                                         uint32_t pulse_cmd)
{
    if ((axis == NULL) || (axis->bound == 0U))
    {
        return 0U;
    }

    if (pulse_cmd == 0U)
    {
        return gimbal_axis_stop(axis);
    }

    if (speed_rpm > TASK_STEPPER_POS_MAX_RPM)
    {
        speed_rpm = TASK_STEPPER_POS_MAX_RPM;
    }

    if (!mod_stepper_position(&axis->ctx, dir_cmd, speed_rpm, 0U, pulse_cmd, false, false))
    {
        axis->cmd_drop_count++;
        return 0U;
    }

    axis->last_speed_cmd = 0U;
    axis->last_pulse_cmd = pulse_cmd;
    axis->last_dir_valid = 0U;
    axis->cmd_ok_count++;
    return 1U;
}

static void gimbal_reset_feedforward(void)
{
    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        feedforward_reset(&s_axes[i].ff);
        s_axes[i].ff_out = 0.0f;
    }
}

/* 利用底盘编码器累计位置差分更新双轴前馈输出 */
static void gimbal_update_feedforward(void)
{
#if (TASK_STEPPER_FEEDFORWARD_ENABLE != 0U)
    mod_motor_ctx_t *motor_ctx = mod_motor_get_default_ctx();
    int64_t left_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_LEFT);
    int64_t right_pos = mod_motor_get_position(motor_ctx, MOD_MOTOR_RIGHT);
    int64_t avg_pos = (left_pos + right_pos) / 2;

    /* X 轴前馈取左轮负向位移以匹配云台机械坐标系，Y 轴按均值预留 */
    s_axes[GIMBAL_AXIS_X].ff_out = feedforward_update_pos(&s_axes[GIMBAL_AXIS_X].ff, -left_pos);
    s_axes[GIMBAL_AXIS_Y].ff_out = feedforward_update_pos(&s_axes[GIMBAL_AXIS_Y].ff, avg_pos);
#endif
}

/* 短时丢帧容忍：按上次速度推进任务层位置估计，防止软限位漂移 */
static void gimbal_axis_predict_pos(gimbal_axis_t *axis)
{
    int32_t motion_sign;
    uint32_t remain;
    uint32_t pulse_step;

    if ((axis == NULL) || (axis->last_speed_cmd == 0U) || (axis->last_dir_valid == 0U))
    {
        if (axis != NULL)
        {
            axis->last_pulse_cmd = 0U;
        }
        return;
    }

    motion_sign = (axis->last_dir_cmd == MOD_STEPPER_DIR_CW) ? 1 : -1;
    remain = gimbal_axis_remain_pulse(axis, motion_sign);
    if (remain == 0U)
    {
        (void)gimbal_axis_stop(axis);
        return;
    }

    pulse_step = min_u32(gimbal_rpm_to_cycle_pulse(axis->last_speed_cmd), remain);
    axis->pos_pulse = clamp_i32(axis->pos_pulse + motion_sign * (int32_t)pulse_step,
                                -axis->limit_abs,
                                axis->limit_abs);
    axis->last_pulse_cmd = pulse_step;
}

static void gimbal_axis_control(gimbal_axis_t *axis, int16_t err, uint8_t chassis_mode)
{
    float pid_out;
    float cmd_out;
    mod_stepper_dir_e dir_cmd;
    int32_t motion_sign = 1;
    uint32_t remain;
    uint32_t pulse_cmd;
    uint16_t speed_cmd;
    bool use_ff = (chassis_mode == TASK_DCC_MODE_STRAIGHT) && (TASK_STEPPER_FEEDFORWARD_ENABLE != 0U);

    if ((axis == NULL) || (axis->enabled == 0U) || (axis->bound == 0U))
    {
        return;
    }

    /* 小误差区仅用纯比例抑制积分超调，大误差区切入完整位置式 PI */
    if ((err >= -(int16_t)TASK_STEPPER_KP_ONLY_ERR_THRESH) &&
        (err <= (int16_t)TASK_STEPPER_KP_ONLY_ERR_THRESH))
    {
        PID_Pos_Reset(&axis->pos_pid);
        pid_out = (float)err * TASK_STEPPER_KP_ONLY_KP;
    }
    else
    {
        PID_Pos_SetTarget(&axis->pos_pid, (float)err);
        pid_out = PID_Pos_Compute(&axis->pos_pid, 0.0f);
    }

    if (use_ff)
    {
        cmd_out = pid_out + ((axis->logic_id == TASK_STEPPER_AXIS_X_ID) ? axis->ff_out : 0.0f);
    }
    else
    {
        if ((err > -(int16_t)TASK_STEPPER_ERR_DEADBAND) &&
            (err < (int16_t)TASK_STEPPER_ERR_DEADBAND))
        {
            (void)gimbal_axis_stop(axis);
            PID_Pos_Reset(&axis->pos_pid);
            return;
        }
        cmd_out = pid_out;
    }

    /* 过滤亚脉冲级微弱输出，避免云台高频微抖 */
    if (fabsf(cmd_out) < 0.5f)
    {
        (void)gimbal_axis_stop(axis);
        return;
    }

    gimbal_resolve_direction(axis, use_ff ? cmd_out : (float)err, &dir_cmd, &motion_sign);

    remain = gimbal_axis_remain_pulse(axis, motion_sign);
    if (remain == 0U)
    {
        (void)gimbal_axis_stop(axis);
        return;
    }

    pulse_cmd = (uint32_t)(fabsf(cmd_out) + 0.5f);
    pulse_cmd = min_u32((pulse_cmd == 0U) ? 1U : pulse_cmd, remain);

    speed_cmd = gimbal_pulse_to_rpm(pulse_cmd);
    if (gimbal_axis_move_relative(axis, dir_cmd, (speed_cmd == 0U) ? 1U : speed_cmd, pulse_cmd) != 0U)
    {
        axis->pos_pulse = clamp_i32(axis->pos_pulse + motion_sign * (int32_t)pulse_cmd,
                                    -axis->limit_abs,
                                    axis->limit_abs);
    }
}

static void gimbal_stop_all(void)
{
    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        if ((s_axes[i].enabled != 0U) && (s_axes[i].bound != 0U))
        {
            (void)mod_stepper_stop(&s_axes[i].ctx, false);
        }
        s_axes[i].last_speed_cmd = 0U;
        s_axes[i].last_pulse_cmd = 0U;
        s_axes[i].last_dir_valid = 0U;
        PID_Pos_Reset(&s_axes[i].pos_pid);
    }
    gimbal_reset_feedforward();
}

static uint8_t gimbal_fetch_vision_frame(void)
{
    mod_k230_ctx_t *k230_ctx = mod_k230_get_default_ctx();
    mod_k230_frame_data_t frame;

    s_gimbal_state.k230_bound = mod_k230_is_bound(k230_ctx);
    if (!s_gimbal_state.k230_bound || !mod_k230_get_latest_frame(k230_ctx, &frame))
    {
        return 0U;
    }

    s_gimbal_state.motor1_id = frame.motor1_id;
    s_gimbal_state.err_x = frame.err1;
    s_gimbal_state.motor2_id = frame.motor2_id;
    s_gimbal_state.err_y = frame.err2;
    s_gimbal_state.frame_update_count++;
    return 1U;
}

static void gimbal_dispatch_frame(uint8_t chassis_mode)
{
    gimbal_axis_t *axis1 = gimbal_find_axis(s_gimbal_state.motor1_id);
    gimbal_axis_t *axis2 = gimbal_find_axis(s_gimbal_state.motor2_id);

    if (axis1 != NULL)
    {
        gimbal_axis_control(axis1, s_gimbal_state.err_x, chassis_mode);
    }
    if (axis2 != NULL)
    {
        gimbal_axis_control(axis2, s_gimbal_state.err_y, chassis_mode);
    }
}

static void gimbal_report_vofa(void)
{
#if (TASK_STEPPER_VOFA_ENABLE != 0U)
    mod_vofa_ctx_t *vofa_ctx = mod_vofa_get_default_ctx();
    float payload[3];

    s_gimbal_state.vofa_bound = mod_vofa_is_bound(vofa_ctx);
    if (!s_gimbal_state.vofa_bound)
    {
        s_gimbal_state.vofa_tx_drop_count++;
        return;
    }

    payload[0] = (float)s_gimbal_state.err_x;
    payload[1] = (float)s_gimbal_state.err_y;
    payload[2] = s_axes[GIMBAL_AXIS_X].ff_out;

    if (mod_vofa_send_float_ctx(vofa_ctx, TASK_STEPPER_VOFA_TAG, payload, 3U))
    {
        s_gimbal_state.vofa_tx_ok_count++;
    }
    else
    {
        s_gimbal_state.vofa_tx_drop_count++;
    }
#else
    s_gimbal_state.vofa_bound = false;
#endif
}

static uint8_t gimbal_bind_axis(gimbal_axis_t *axis, UART_HandleTypeDef *huart, uint8_t driver_addr)
{
    mod_stepper_bind_t bind;
    uint8_t ok;

    if ((axis == NULL) || (huart == NULL) || (driver_addr == 0U))
    {
        return 0U;
    }

    memset(&bind, 0, sizeof(bind));
    bind.huart = huart;
    bind.tx_mutex = PcMutexHandle;
    bind.driver_addr = driver_addr;

    ok = (uint8_t)(axis->ctx.inited
                       ? mod_stepper_bind(&axis->ctx, &bind)
                       : mod_stepper_ctx_init(&axis->ctx, &bind));
    axis->bound = ok;
    return ok;
}

static void gimbal_publish_state(uint8_t chassis_mode, uint8_t chassis_state)
{
    s_gimbal_state.x_axis_bound = (s_axes[GIMBAL_AXIS_X].bound != 0U);
    s_gimbal_state.y_axis_bound = (s_axes[GIMBAL_AXIS_Y].bound != 0U);
    s_gimbal_state.chassis_mode = chassis_mode;
    s_gimbal_state.chassis_state = chassis_state;

    s_gimbal_state.x_pos_pulse = s_axes[GIMBAL_AXIS_X].pos_pulse;
    s_gimbal_state.y_pos_pulse = s_axes[GIMBAL_AXIS_Y].pos_pulse;
    s_gimbal_state.x_last_pulse_cmd = s_axes[GIMBAL_AXIS_X].last_pulse_cmd;
    s_gimbal_state.y_last_pulse_cmd = s_axes[GIMBAL_AXIS_Y].last_pulse_cmd;
    s_gimbal_state.x_last_speed_cmd = s_axes[GIMBAL_AXIS_X].last_speed_cmd;
    s_gimbal_state.y_last_speed_cmd = s_axes[GIMBAL_AXIS_Y].last_speed_cmd;

    s_gimbal_state.x_cmd_ok_count = s_axes[GIMBAL_AXIS_X].cmd_ok_count;
    s_gimbal_state.y_cmd_ok_count = s_axes[GIMBAL_AXIS_Y].cmd_ok_count;
    s_gimbal_state.x_cmd_drop_count = s_axes[GIMBAL_AXIS_X].cmd_drop_count;
    s_gimbal_state.y_cmd_drop_count = s_axes[GIMBAL_AXIS_Y].cmd_drop_count;
}

bool task_stepper_prepare_channels(void)
{
    static const struct
    {
        uint8_t logic_id;
        uint8_t enabled;
        int32_t limit_abs;
        uint8_t dir_invert;
        UART_HandleTypeDef *huart;
        uint8_t driver_addr;
        float ff_gain;
    } axis_cfg[GIMBAL_AXIS_COUNT] = {
        [GIMBAL_AXIS_X] = {
            .logic_id = TASK_STEPPER_AXIS_X_ID,
            .enabled = TASK_STEPPER_ENABLE_X_AXIS,
            .limit_abs = TASK_STEPPER_X_LIMIT_PULSE,
            .dir_invert = TASK_STEPPER_X_DIR_INVERT,
            .huart = &huart5,
            .driver_addr = TASK_STEPPER_X_DRIVER_ADDR,
            .ff_gain = TASK_STEPPER_FF_X_GAIN,
        },
        [GIMBAL_AXIS_Y] = {
            .logic_id = TASK_STEPPER_AXIS_Y_ID,
            .enabled = TASK_STEPPER_ENABLE_Y_AXIS,
            .limit_abs = TASK_STEPPER_Y_LIMIT_PULSE,
            .dir_invert = TASK_STEPPER_Y_DIR_INVERT,
            .huart = &huart2,
            .driver_addr = TASK_STEPPER_Y_DRIVER_ADDR,
            .ff_gain = TASK_STEPPER_FF_Y_GAIN,
        },
    };

    bool all_ok = true;

    memset(&s_gimbal_state, 0, sizeof(s_gimbal_state));
    memset(s_axes, 0, sizeof(s_axes));

    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
    {
        s_axes[i].logic_id = axis_cfg[i].logic_id;
        s_axes[i].enabled = axis_cfg[i].enabled;
        s_axes[i].limit_abs = axis_cfg[i].limit_abs;
        s_axes[i].dir_invert = axis_cfg[i].dir_invert;

        PID_Pos_Init(&s_axes[i].pos_pid,
                     TASK_STEPPER_POS_PID_KP,
                     TASK_STEPPER_POS_PID_KI,
                     TASK_STEPPER_POS_PID_KD,
                     TASK_STEPPER_POS_PID_OUT_MAX_PULSE,
                     TASK_STEPPER_POS_PID_INTEGRAL_MAX);

        feedforward_init(&s_axes[i].ff,
                         axis_cfg[i].ff_gain,
                         TASK_STEPPER_FF_MAX_PULSE,
                         TASK_STEPPER_FF_LPF_ALPHA);

        if (s_axes[i].enabled != 0U)
        {
            if (gimbal_bind_axis(&s_axes[i], axis_cfg[i].huart, axis_cfg[i].driver_addr) == 0U)
            {
                all_ok = false;
            }
        }
    }

    s_gimbal_state.x_axis_bound = (s_axes[GIMBAL_AXIS_X].bound != 0U);
    s_gimbal_state.y_axis_bound = (s_axes[GIMBAL_AXIS_Y].bound != 0U);
    s_gimbal_state.configured = all_ok;
    s_gimbal_ready = true;
    return all_ok;
}

bool task_stepper_is_ready(void)
{
    return s_gimbal_ready;
}

bool task_stepper_send_velocity(uint8_t logic_id, mod_stepper_dir_e dir, uint16_t vel_rpm, uint8_t acc, bool sync_flag)
{
    gimbal_axis_t *axis = gimbal_find_axis(logic_id);

    if ((axis == NULL) || (axis->enabled == 0U) || (axis->bound == 0U))
    {
        return false;
    }

    if (vel_rpm > TASK_STEPPER_VEL_MAX_RPM)
    {
        vel_rpm = TASK_STEPPER_VEL_MAX_RPM;
    }

    return mod_stepper_velocity(&axis->ctx, dir, vel_rpm, acc, sync_flag);
}

bool task_stepper_send_position(uint8_t logic_id,
                                mod_stepper_dir_e dir,
                                uint16_t vel_rpm,
                                uint8_t acc,
                                uint32_t pulse,
                                bool absolute_mode,
                                bool sync_flag)
{
    gimbal_axis_t *axis = gimbal_find_axis(logic_id);

    if ((axis == NULL) || (axis->enabled == 0U) || (axis->bound == 0U))
    {
        return false;
    }

    if (vel_rpm > TASK_STEPPER_POS_MAX_RPM)
    {
        vel_rpm = TASK_STEPPER_POS_MAX_RPM;
    }

    return mod_stepper_position(&axis->ctx, dir, vel_rpm, acc, pulse, absolute_mode, sync_flag);
}

void StartStepperTask(void *argument)
{
    uint8_t prev_enable = 0U;
    uint8_t prev_mode = TASK_DCC_MODE_IDLE;
    uint8_t no_frame_cycles = 0U;
    uint32_t next_wake;

    (void)argument;

    task_wait_init_done();

#if (TASK_STEPPER_STARTUP_ENABLE == 0U)
    (void)osThreadSuspend(osThreadGetId());
    for (;;)
    {
        osDelay(osWaitForever);
    }
#endif

    if (!task_stepper_is_ready())
    {
        (void)task_stepper_prepare_channels();
    }

    next_wake = osKernelGetTickCount();

    for (;;)
    {
        uint8_t chassis_mode = task_dcc_get_mode();
        uint8_t chassis_state = task_dcc_get_run_state();
        uint8_t control_enable = (uint8_t)((chassis_state == TASK_DCC_RUN_ON) &&
                                           ((chassis_mode == TASK_DCC_MODE_STRAIGHT) ||
                                            (chassis_mode == TASK_DCC_MODE_TRACK)));

        for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
        {
            if (s_axes[i].bound != 0U)
            {
                mod_stepper_process(&s_axes[i].ctx);
            }
        }

        /* 刚切入使能态时先清理残留运动与积分状态 */
        if ((control_enable != 0U) && (prev_enable == 0U))
        {
            gimbal_stop_all();
            no_frame_cycles = 0U;
        }

        if (control_enable != 0U)
        {
            if (chassis_mode != prev_mode)
            {
                gimbal_reset_feedforward();
            }

            if (chassis_mode == TASK_DCC_MODE_STRAIGHT)
            {
                gimbal_update_feedforward();
            }

            if (gimbal_fetch_vision_frame() != 0U)
            {
                no_frame_cycles = 0U;
                gimbal_dispatch_frame(chassis_mode);
            }
            else
            {
                if (no_frame_cycles < 255U)
                {
                    no_frame_cycles++;
                }

                if (no_frame_cycles >= TASK_STEPPER_NO_FRAME_STOP_CYCLES)
                {
                    gimbal_stop_all();
                }
                else
                {
                    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; i++)
                    {
                        if (s_axes[i].enabled != 0U)
                        {
                            gimbal_axis_predict_pos(&s_axes[i]);
                        }
                    }
                }
            }
        }
        else if (prev_enable != 0U)
        {
            no_frame_cycles = 0U;
            gimbal_stop_all();
        }
        else
        {
            no_frame_cycles = 0U;
        }

        prev_mode = chassis_mode;
        prev_enable = control_enable;

        gimbal_publish_state(chassis_mode, chassis_state);
        gimbal_report_vofa();

        next_wake += TASK_STEPPER_PERIOD_MS;
        (void)osDelayUntil(next_wake);
    }
}

const task_stepper_state_t *task_stepper_get_state(uint8_t logic_id)
{
    (void)logic_id;
    return s_gimbal_ready ? &s_gimbal_state : NULL;
}
