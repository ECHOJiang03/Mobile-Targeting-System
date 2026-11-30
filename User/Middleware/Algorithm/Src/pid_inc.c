/**
 * @file    pid_inc.c
 * @brief   增量式 PID 算法实现
 */
#include "pid_inc.h"
#include <stddef.h>

/* 初始化增量式 PID 参数并复位运行时状态 */
void PID_Inc_Init(pid_inc_t *pid, float kp, float ki, float kd, float out_max)
{
    if (pid != NULL)
    {
        if (out_max < 0.0f)
            out_max = -out_max;

        pid->kp = kp;
        pid->ki = ki;
        pid->kd = kd;
        pid->out_max = out_max;
        pid->out_min = -out_max;
        PID_Inc_Reset(pid);
    }
}

/* 更新增量式 PID 目标值 */
void PID_Inc_SetTarget(pid_inc_t *pid, float target)
{
    if (pid != NULL)
        pid->target = target;
}

/* 执行一次增量式 PID 迭代计算并限幅 */
float PID_Inc_Compute(pid_inc_t *pid, float measure)
{
    float output = 0.0f;

    if (pid != NULL)
    {
        float delta_out;

        pid->measure = measure;
        pid->error = pid->target - pid->measure;

        /* delta_u = Kp*(e(k)-e(k-1)) + Ki*e(k) + Kd*(e(k)-2*e(k-1)+e(k-2)) */
        delta_out = pid->kp * (pid->error - pid->last_error) +
                    pid->ki * pid->error +
                    pid->kd * (pid->error - (2.0f * pid->last_error) + pid->prev_error);

        pid->output += delta_out;
        if (pid->output > pid->out_max)
            pid->output = pid->out_max;
        else if (pid->output < pid->out_min)
            pid->output = pid->out_min;

        pid->prev_error = pid->last_error;
        pid->last_error = pid->error;
        output = pid->output;
    }

    return output;
}

/* 清零增量式 PID 误差与输出缓存 */
void PID_Inc_Reset(pid_inc_t *pid)
{
    if (pid != NULL)
    {
        pid->target = 0.0f;
        pid->measure = 0.0f;
        pid->error = 0.0f;
        pid->last_error = 0.0f;
        pid->prev_error = 0.0f;
        pid->output = 0.0f;
    }
}
