/**
 * @file    pid_pos.c
 * @brief   位置式 PID 算法实现（带积分抗饱和与输出限幅）
 */
#include "pid_pos.h"
#include <stddef.h>

/* 浮点区间限幅 */
static float clamp_float(float value, float min_val, float max_val)
{
    float ret = value;

    if (ret < min_val)
        ret = min_val;
    else if (ret > max_val)
        ret = max_val;

    return ret;
}

/* 初始化位置式 PID 参数及默认对称限幅 */
void PID_Pos_Init(pid_pos_t *pid, float kp, float ki, float kd, float out_max, float integral_max)
{
    if (pid != NULL)
    {
        if (out_max < 0.0f)
            out_max = -out_max;
        if (integral_max < 0.0f)
            integral_max = -integral_max;

        pid->kp = kp;
        pid->ki = ki;
        pid->kd = kd;
        pid->out_max = out_max;
        pid->out_min = -out_max;
        pid->integral_max = integral_max;
        pid->integral_min = -integral_max;
        PID_Pos_Reset(pid);
    }
}

/* 使用默认配置宏初始化位置式 PID */
void PID_Pos_InitByConfig(pid_pos_t *pid)
{
    if (pid != NULL)
    {
        PID_Pos_Init(pid, (float)MOTOR_SPEED_KP, (float)MOTOR_SPEED_KI, (float)MOTOR_SPEED_KD,
                     PID_POS_OUTPUT_MAX_DEFAULT, PID_POS_INTEGRAL_MAX_DEFAULT);
        PID_Pos_SetTarget(pid, (float)MOTOR_TARGET_SPEED);
    }
}

/* 更新位置式 PID 目标值 */
void PID_Pos_SetTarget(pid_pos_t *pid, float target)
{
    if (pid != NULL)
        pid->target = target;
}

/* 动态调整输出限幅并裁剪历史输出 */
void PID_Pos_SetOutputLimit(pid_pos_t *pid, float out_min, float out_max)
{
    if (pid != NULL)
    {
        if (out_min > out_max)
        {
            float temp = out_min;
            out_min = out_max;
            out_max = temp;
        }

        pid->out_min = out_min;
        pid->out_max = out_max;
        pid->output = clamp_float(pid->output, pid->out_min, pid->out_max);
    }
}

/* 动态调整积分限幅并裁剪历史积分 */
void PID_Pos_SetIntegralLimit(pid_pos_t *pid, float integral_min, float integral_max)
{
    if (pid != NULL)
    {
        if (integral_min > integral_max)
        {
            float temp = integral_min;
            integral_min = integral_max;
            integral_max = temp;
        }

        pid->integral_min = integral_min;
        pid->integral_max = integral_max;
        pid->integral = clamp_float(pid->integral, pid->integral_min, pid->integral_max);
    }
}

/* 执行一次位置式 PID 计算（含积分抗饱和与输出限幅） */
float PID_Pos_Compute(pid_pos_t *pid, float measure)
{
    float output = 0.0f;

    if (pid != NULL)
    {
        float derivative;

        pid->measure = measure;
        pid->error = pid->target - pid->measure;
        pid->integral = clamp_float(pid->integral + pid->error, pid->integral_min, pid->integral_max);
        derivative = pid->error - pid->last_error;

        output = (pid->kp * pid->error) + (pid->ki * pid->integral) + (pid->kd * derivative);
        output = clamp_float(output, pid->out_min, pid->out_max);

        pid->output = output;
        pid->last_error = pid->error;
    }

    return output;
}

/* 清零位置式 PID 积分与误差历史 */
void PID_Pos_Reset(pid_pos_t *pid)
{
    if (pid != NULL)
    {
        pid->target = 0.0f;
        pid->measure = 0.0f;
        pid->error = 0.0f;
        pid->last_error = 0.0f;
        pid->integral = 0.0f;
        pid->output = 0.0f;
    }
}
