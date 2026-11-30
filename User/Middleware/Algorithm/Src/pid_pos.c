/**
 * @file    pid_pos.c
 * @brief   位置式 PID 实现。
 * @details
 * 1. 文件作用：实现位置式 PID 初始化、限幅配置、迭代计算与复位逻辑。
 * 2. 上下层绑定：上层由控制任务周期调用；下层不依赖硬件接口。
 */
#include "pid_pos.h"
#include <stddef.h>

/**
 * @brief 对浮点值执行区间限幅。
 * @param value 待限幅值。
 * @param min 下限值。
 * @param max 上限值。
 * @return float 限幅后的值。
 */
static float clamp_float(float value, float min, float max)
{
    float result = value;

    if (result < min)
    {
        result = min;
    }

    if (result > max)
    {
        result = max;
    }

    return result;
}

/**
 * @brief 初始化位置式 PID 参数与默认限幅。
 * @param pid PID 对象指针。
 * @param kp 比例系数。
 * @param ki 积分系数。
 * @param kd 微分系数。
 * @param out_max 输出绝对值上限。
 * @param integral_max 积分绝对值上限。
 */
void PID_Pos_Init(pid_pos_t *pid, float kp, float ki, float kd, float out_max, float integral_max)
{
    if (pid == NULL)
    {
        return;
    }

    if (out_max < 0.0f)
    {
        out_max = -out_max;
    }

    if (integral_max < 0.0f)
    {
        integral_max = -integral_max;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->out_max = out_max;
    pid->out_min = -out_max;
    pid->integral_max = integral_max;
    pid->integral_min = -integral_max;

    PID_Pos_Reset(pid);
}

/**
 * @brief 使用 `pid_config.h` 默认参数初始化位置式 PID。
 * @param pid PID 对象指针。
 */
void PID_Pos_InitByConfig(pid_pos_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    PID_Pos_Init(pid,
                 (float)MOTOR_SPEED_KP,
                 (float)MOTOR_SPEED_KI,
                 (float)MOTOR_SPEED_KD,
                 PID_POS_OUTPUT_MAX_DEFAULT,
                 PID_POS_INTEGRAL_MAX_DEFAULT);

    PID_Pos_SetTarget(pid, (float)MOTOR_TARGET_SPEED);
}

/**
 * @brief 设置位置式 PID 目标值。
 * @param pid PID 对象指针。
 * @param target 目标值。
 */
void PID_Pos_SetTarget(pid_pos_t *pid, float target)
{
    if (pid == NULL)
    {
        return;
    }

    pid->target = target;
}

/**
 * @brief 设置输出限幅区间，并裁剪当前输出。
 * @param pid PID 对象指针。
 * @param out_min 输出下限。
 * @param out_max 输出上限。
 */
void PID_Pos_SetOutputLimit(pid_pos_t *pid, float out_min, float out_max)
{
    float temp = 0.0f;

    if (pid == NULL)
    {
        return;
    }

    if (out_min > out_max)
    {
        temp = out_min;
        out_min = out_max;
        out_max = temp;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->output = clamp_float(pid->output, pid->out_min, pid->out_max);
}

/**
 * @brief 设置积分限幅区间，并裁剪当前积分。
 * @param pid PID 对象指针。
 * @param integral_min 积分下限。
 * @param integral_max 积分上限。
 */
void PID_Pos_SetIntegralLimit(pid_pos_t *pid, float integral_min, float integral_max)
{
    float temp = 0.0f;

    if (pid == NULL)
    {
        return;
    }

    if (integral_min > integral_max)
    {
        temp = integral_min;
        integral_min = integral_max;
        integral_max = temp;
    }

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;

    pid->integral = clamp_float(pid->integral, pid->integral_min, pid->integral_max);
}

/**
 * @brief 执行一次位置式 PID 计算。
 * @param pid PID 对象指针。
 * @param measure 当前测量值。
 * @return float 限幅后的输出值。
 */
float PID_Pos_Compute(pid_pos_t *pid, float measure)
{
    float output = 0.0f;

    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->measure = measure;
    pid->error = pid->target - pid->measure;

    pid->integral += pid->error;
    pid->integral = clamp_float(pid->integral, pid->integral_min, pid->integral_max);

    pid->p_term = pid->kp * pid->error;
    pid->i_term = pid->ki * pid->integral;
    pid->d_term = pid->kd * (pid->error - pid->last_error);

    output = pid->p_term + pid->i_term + pid->d_term;
    output = clamp_float(output, pid->out_min, pid->out_max);

    pid->output = output;
    pid->last_error = pid->error;

    return output;
}

/**
 * @brief 复位位置式 PID 运行状态。
 * @param pid PID 对象指针。
 */
void PID_Pos_Reset(pid_pos_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->target = 0.0f;
    pid->measure = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->p_term = 0.0f;
    pid->i_term = 0.0f;
    pid->d_term = 0.0f;
    pid->output = 0.0f;
}
