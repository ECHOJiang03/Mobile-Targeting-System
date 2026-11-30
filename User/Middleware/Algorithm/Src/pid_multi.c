/**
 * @file    pid_multi.c
 * @brief   多环 PID 组合实现。
 * @details
 * 1. 文件作用：实现串级 PID 初始化、模式切换与双环计算流程。
 * 2. 上下层绑定：上层由任务层周期调用；下层复用 `pid_pos` 与 `pid_inc`。
 */
#include "pid_multi.h"
#include <stddef.h>

/**
 * @brief 默认参数区（允许在 `pid_config.h` 中通过同名宏覆盖）。
 */
#ifdef MOTOR_POSITION_KP
#define PID_MULTI_OUTER_KP_DEFAULT ((float)MOTOR_POSITION_KP)
#else
#define PID_MULTI_OUTER_KP_DEFAULT (1.0f)
#endif

#ifdef MOTOR_POSITION_KI
#define PID_MULTI_OUTER_KI_DEFAULT ((float)MOTOR_POSITION_KI)
#else
#define PID_MULTI_OUTER_KI_DEFAULT (0.0f)
#endif

#ifdef MOTOR_POSITION_KD
#define PID_MULTI_OUTER_KD_DEFAULT ((float)MOTOR_POSITION_KD)
#else
#define PID_MULTI_OUTER_KD_DEFAULT (0.0f)
#endif

#define PID_MULTI_INNER_KP_DEFAULT ((float)MOTOR_SPEED_KP)
#define PID_MULTI_INNER_KI_DEFAULT ((float)MOTOR_SPEED_KI)
#define PID_MULTI_INNER_KD_DEFAULT ((float)MOTOR_SPEED_KD)

#ifdef MOTOR_POSITION_OUTPUT_MAX
#define PID_MULTI_OUTER_OUT_MAX_DEFAULT ((float)MOTOR_POSITION_OUTPUT_MAX)
#else
#define PID_MULTI_OUTER_OUT_MAX_DEFAULT (500.0f)
#endif

#ifdef MOTOR_POSITION_INTEGRAL_MAX
#define PID_MULTI_OUTER_INT_MAX_DEFAULT ((float)MOTOR_POSITION_INTEGRAL_MAX)
#else
#define PID_MULTI_OUTER_INT_MAX_DEFAULT (200.0f)
#endif

#ifdef MOTOR_SPEED_OUTPUT_MAX
#define PID_MULTI_INNER_OUT_MAX_DEFAULT ((float)MOTOR_SPEED_OUTPUT_MAX)
#else
#define PID_MULTI_INNER_OUT_MAX_DEFAULT (1000.0f)
#endif

#ifdef MOTOR_SPEED_INTEGRAL_MAX
#define PID_MULTI_INNER_INT_MAX_DEFAULT ((float)MOTOR_SPEED_INTEGRAL_MAX)
#else
#define PID_MULTI_INNER_INT_MAX_DEFAULT (400.0f)
#endif

#ifdef MOTOR_INNER_TARGET_MAX
#define PID_MULTI_INNER_TARGET_MAX_DEFAULT ((float)MOTOR_INNER_TARGET_MAX)
#else
#define PID_MULTI_INNER_TARGET_MAX_DEFAULT ((float)MOTOR_TARGET_SPEED)
#endif

/**
 * @brief 对浮点值执行区间限幅。
 * @param value 待限幅值。
 * @param min 下限。
 * @param max 上限。
 * @return float 限幅后结果。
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
 * @brief 根据算法类型运行单个 PID 环。
 * @param algo 算法类型。
 * @param pos 位置式 PID 对象指针。
 * @param inc 增量式 PID 对象指针。
 * @param target 目标值。
 * @param measure 测量值。
 * @return float 当前环输出值。
 */
static float run_single_loop(pid_algo_e algo, pid_pos_t *pos, pid_inc_t *inc, float target, float measure)
{
    float output = 0.0f;

    if (algo == PID_ALGO_POSITION)
    {
        PID_Pos_SetTarget(pos, target);
        output = PID_Pos_Compute(pos, measure);
    }
    else
    {
        PID_Inc_SetTarget(inc, target);
        output = PID_Inc_Compute(inc, measure);
    }

    return output;
}

/**
 * @brief 初始化多环 PID 对象与默认参数。
 * @param multi 多环 PID 对象指针。
 */
void PID_Multi_Init(pid_multi_t *multi)
{
    if (multi == NULL)
    {
        return;
    }

    multi->cascade_enable = 1U;
    multi->outer_algo = PID_ALGO_POSITION;
    multi->inner_algo = PID_ALGO_INCREMENT;

    multi->inner_target_max = PID_MULTI_INNER_TARGET_MAX_DEFAULT;
    multi->inner_target_min = -PID_MULTI_INNER_TARGET_MAX_DEFAULT;

    PID_Pos_Init(&multi->outer_pos,
                 PID_MULTI_OUTER_KP_DEFAULT,
                 PID_MULTI_OUTER_KI_DEFAULT,
                 PID_MULTI_OUTER_KD_DEFAULT,
                 PID_MULTI_OUTER_OUT_MAX_DEFAULT,
                 PID_MULTI_OUTER_INT_MAX_DEFAULT);
    PID_Inc_Init(&multi->outer_inc,
                 PID_MULTI_OUTER_KP_DEFAULT,
                 PID_MULTI_OUTER_KI_DEFAULT,
                 PID_MULTI_OUTER_KD_DEFAULT,
                 PID_MULTI_OUTER_OUT_MAX_DEFAULT);

    PID_Pos_Init(&multi->inner_pos,
                 PID_MULTI_INNER_KP_DEFAULT,
                 PID_MULTI_INNER_KI_DEFAULT,
                 PID_MULTI_INNER_KD_DEFAULT,
                 PID_MULTI_INNER_OUT_MAX_DEFAULT,
                 PID_MULTI_INNER_INT_MAX_DEFAULT);
    PID_Inc_Init(&multi->inner_inc,
                 PID_MULTI_INNER_KP_DEFAULT,
                 PID_MULTI_INNER_KI_DEFAULT,
                 PID_MULTI_INNER_KD_DEFAULT,
                 PID_MULTI_INNER_OUT_MAX_DEFAULT);

    PID_Multi_Reset(multi);
    multi->target = (float)MOTOR_TARGET_SPEED;
}

/**
 * @brief 复位多环 PID 运行态。
 * @param multi 多环 PID 对象指针。
 */
void PID_Multi_Reset(pid_multi_t *multi)
{
    if (multi == NULL)
    {
        return;
    }

    multi->target = 0.0f;
    multi->outer_feedback = 0.0f;
    multi->inner_feedback = 0.0f;
    multi->inner_target = 0.0f;
    multi->output = 0.0f;

    PID_Pos_Reset(&multi->outer_pos);
    PID_Inc_Reset(&multi->outer_inc);
    PID_Pos_Reset(&multi->inner_pos);
    PID_Inc_Reset(&multi->inner_inc);
}

/**
 * @brief 设置串级使能状态。
 * @param multi 多环 PID 对象指针。
 * @param enable 非 0 启用串级，0 禁用串级。
 */
void PID_Multi_SetCascadeEnable(pid_multi_t *multi, uint8_t enable)
{
    if (multi == NULL)
    {
        return;
    }

    multi->cascade_enable = (enable != 0U) ? 1U : 0U;
}

/**
 * @brief 设置外环算法类型。
 * @param multi 多环 PID 对象指针。
 * @param algo 外环算法类型。
 */
void PID_Multi_SetOuterAlgo(pid_multi_t *multi, pid_algo_e algo)
{
    if (multi == NULL)
    {
        return;
    }

    if ((algo == PID_ALGO_POSITION) || (algo == PID_ALGO_INCREMENT))
    {
        multi->outer_algo = algo;
    }
}

/**
 * @brief 设置内环算法类型。
 * @param multi 多环 PID 对象指针。
 * @param algo 内环算法类型。
 */
void PID_Multi_SetInnerAlgo(pid_multi_t *multi, pid_algo_e algo)
{
    if (multi == NULL)
    {
        return;
    }

    if ((algo == PID_ALGO_POSITION) || (algo == PID_ALGO_INCREMENT))
    {
        multi->inner_algo = algo;
    }
}

/**
 * @brief 设置系统总目标。
 * @param multi 多环 PID 对象指针。
 * @param target 总目标值。
 */
void PID_Multi_SetTarget(pid_multi_t *multi, float target)
{
    if (multi == NULL)
    {
        return;
    }

    multi->target = target;
}

/**
 * @brief 设置内环目标限幅区间。
 * @param multi 多环 PID 对象指针。
 * @param target_min 内环目标下限。
 * @param target_max 内环目标上限。
 */
void PID_Multi_SetInnerTargetLimit(pid_multi_t *multi, float target_min, float target_max)
{
    float temp = 0.0f;

    if (multi == NULL)
    {
        return;
    }

    if (target_min > target_max)
    {
        temp = target_min;
        target_min = target_max;
        target_max = temp;
    }

    multi->inner_target_min = target_min;
    multi->inner_target_max = target_max;

    multi->inner_target = clamp_float(multi->inner_target, multi->inner_target_min, multi->inner_target_max);
}

/**
 * @brief 执行一次多环 PID 计算。
 * @param multi 多环 PID 对象指针。
 * @param outer_feedback 外环反馈值。
 * @param inner_feedback 内环反馈值。
 * @return float 最终输出值。
 */
float PID_Multi_Compute(pid_multi_t *multi, float outer_feedback, float inner_feedback)
{
    float outer_output = 0.0f;
    float final_output = 0.0f;

    if (multi == NULL)
    {
        return 0.0f;
    }

    multi->outer_feedback = outer_feedback;
    multi->inner_feedback = inner_feedback;

    if (multi->cascade_enable != 0U)
    {
        outer_output = run_single_loop(multi->outer_algo,
                                       &multi->outer_pos,
                                       &multi->outer_inc,
                                       multi->target,
                                       multi->outer_feedback);

        multi->inner_target = clamp_float(outer_output, multi->inner_target_min, multi->inner_target_max);
    }
    else
    {
        multi->inner_target = clamp_float(multi->target, multi->inner_target_min, multi->inner_target_max);
    }

    final_output = run_single_loop(multi->inner_algo,
                                   &multi->inner_pos,
                                   &multi->inner_inc,
                                   multi->inner_target,
                                   multi->inner_feedback);

    multi->output = final_output;
    return final_output;
}
