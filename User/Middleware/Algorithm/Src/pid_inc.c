/**
 * @file    pid_inc.c
 * @brief   增量式 PID 实现。
 * @details
 * 1. 文件作用：实现增量式 PID 初始化、目标更新、迭代计算与状态复位。
 * 2. 上下层绑定：上层由任务层按固定周期调用；下层不依赖硬件接口。
 */
#include "pid_inc.h"
#include <stddef.h>

/**
 * @brief 初始化增量式 PID 参数并复位内部状态。
 * @param pid PID 对象指针。
 * @param kp 比例系数。
 * @param ki 积分系数。
 * @param kd 微分系数。
 * @param out_max 输出绝对值上限（下限自动对称设置）。
 */
void PID_Inc_Init(pid_inc_t *pid, float kp, float ki, float kd, float out_max)
{
    if (pid == NULL)
    {
        return;
    }

    if (out_max < 0.0f)
    {
        out_max = -out_max;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_max = out_max;
    pid->out_min = -out_max;

    PID_Inc_Reset(pid);
}

/**
 * @brief 设置增量式 PID 目标值。
 * @param pid PID 对象指针。
 * @param target 目标值。
 */
void PID_Inc_SetTarget(pid_inc_t *pid, float target)
{
    if (pid == NULL)
    {
        return;
    }

    pid->target = target;
}

/**
 * @brief 执行一次增量式 PID 计算并返回限幅输出。
 * @param pid PID 对象指针。
 * @param measure 当前测量值。
 * @return float 本周期输出值（空指针时返回 0）。
 */
float PID_Inc_Compute(pid_inc_t *pid, float measure)
{
    float delta_out = 0.0f; // 输出增量：delta_u(k)。
    float output = 0.0f; // 临时输出值：用于统一出口返回。

    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->measure = measure;
    pid->error = pid->target - pid->measure;

    // delta_u = Kp*(e(k)-e(k-1)) + Ki*e(k) + Kd*(e(k)-2e(k-1)+e(k-2))
    delta_out = pid->kp * (pid->error - pid->last_error) +
                pid->ki * pid->error +
                pid->kd * (pid->error - (2.0f * pid->last_error) + pid->prev_error);

    pid->output += delta_out;

    if (pid->output > pid->out_max)
    {
        pid->output = pid->out_max;
    }
    if (pid->output < pid->out_min)
    {
        pid->output = pid->out_min;
    }

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;

    output = pid->output;
    return output;
}

/**
 * @brief 复位增量式 PID 内部状态。
 * @param pid PID 对象指针。
 */
void PID_Inc_Reset(pid_inc_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->target = 0.0f;
    pid->measure = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}
