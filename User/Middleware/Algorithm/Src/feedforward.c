/**
 * @file    feedforward.c
 * @brief   一阶低通平滑前馈补偿器实现
 *
 * 将底盘编码器相邻周期位移差分转化为云台前馈脉冲补偿量，
 * 并通过一阶低通滤波抑制高速采样时的编码器量化抖动。
 */
#include "feedforward.h"
#include <limits.h>
#include <stddef.h>

static float ff_clamp(float value, float min_val, float max_val)
{
    if (value < min_val)
    {
        return min_val;
    }
    if (value > max_val)
    {
        return max_val;
    }
    return value;
}

static int32_t ff_saturate_i64_to_i32(int64_t value)
{
    if (value > (int64_t)INT32_MAX)
    {
        return INT32_MAX;
    }
    if (value < (int64_t)INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)value;
}

void feedforward_init(feedforward_t *ff, float gain_k, float max_out, float lpf_alpha)
{
    if (ff == NULL)
    {
        return;
    }

    ff->gain_k = gain_k;
    ff->max_out = (max_out < 0.0f) ? -max_out : max_out;
    ff->lpf_alpha = ff_clamp(lpf_alpha, 0.05f, 1.0f);
    feedforward_reset(ff);
}

void feedforward_reset(feedforward_t *ff)
{
    if (ff == NULL)
    {
        return;
    }

    ff->inited = false;
    ff->prev_pos = 0;
    ff->filtered_out = 0.0f;
}

float feedforward_update_delta(feedforward_t *ff, float delta)
{
    float raw_out;

    if (ff == NULL)
    {
        return 0.0f;
    }

    raw_out = ff_clamp(delta * ff->gain_k, -ff->max_out, ff->max_out);
    ff->filtered_out = ff->lpf_alpha * raw_out + (1.0f - ff->lpf_alpha) * ff->filtered_out;
    return ff_clamp(ff->filtered_out, -ff->max_out, ff->max_out);
}

float feedforward_update_pos(feedforward_t *ff, int64_t current_pos)
{
    int32_t delta;

    if (ff == NULL)
    {
        return 0.0f;
    }

    /* 首帧仅建立位置基线，避免启动瞬态产生阶跃前馈 */
    if (!ff->inited)
    {
        ff->prev_pos = current_pos;
        ff->filtered_out = 0.0f;
        ff->inited = true;
        return 0.0f;
    }

    delta = ff_saturate_i64_to_i32(current_pos - ff->prev_pos);
    ff->prev_pos = current_pos;
    return feedforward_update_delta(ff, (float)delta);
}
