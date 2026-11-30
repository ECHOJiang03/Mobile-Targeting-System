/**
 * @file    feedforward.c
 * @brief   一阶低通平滑前馈补偿器实现
 */
#include "feedforward.h"
#include <limits.h>
#include <stddef.h>

/* 浮点区间限幅 */
static float ff_clamp(float value, float min_val, float max_val)
{
    float ret = value;

    if (ret < min_val)
        ret = min_val;
    else if (ret > max_val)
        ret = max_val;

    return ret;
}

/* 64 位编码器差分饱和截断到 32 位 */
static int32_t ff_saturate_i64_to_i32(int64_t value)
{
    int32_t ret;

    if (value > (int64_t)INT32_MAX)
        ret = INT32_MAX;
    else if (value < (int64_t)INT32_MIN)
        ret = INT32_MIN;
    else
        ret = (int32_t)value;

    return ret;
}

/* 初始化前馈增益、限幅与一阶低通滤波系数 */
void feedforward_init(feedforward_t *ff, float gain_k, float max_out, float lpf_alpha)
{
    if (ff != NULL)
    {
        ff->gain_k = gain_k;
        ff->max_out = (max_out < 0.0f) ? -max_out : max_out;
        ff->lpf_alpha = ff_clamp(lpf_alpha, 0.05f, 1.0f);
        feedforward_reset(ff);
    }
}

/* 复位前馈内部基线与滤波输出 */
void feedforward_reset(feedforward_t *ff)
{
    if (ff != NULL)
    {
        ff->inited = false;
        ff->prev_pos = 0;
        ff->filtered_out = 0.0f;
    }
}

/* 按本周期增量计算平滑后的前馈输出 */
float feedforward_update_delta(feedforward_t *ff, float delta)
{
    float ret = 0.0f;

    if (ff != NULL)
    {
        float raw_out = ff_clamp(delta * ff->gain_k, -ff->max_out, ff->max_out);
        ff->filtered_out = ff->lpf_alpha * raw_out + (1.0f - ff->lpf_alpha) * ff->filtered_out;
        ret = ff_clamp(ff->filtered_out, -ff->max_out, ff->max_out);
    }

    return ret;
}

/* 按累计位置差分更新前馈输出（首帧仅建立基线） */
float feedforward_update_pos(feedforward_t *ff, int64_t current_pos)
{
    float ret = 0.0f;

    if (ff != NULL)
    {
        if (!ff->inited)
        {
            ff->prev_pos = current_pos;
            ff->filtered_out = 0.0f;
            ff->inited = true;
        }
        else
        {
            int32_t delta = ff_saturate_i64_to_i32(current_pos - ff->prev_pos);
            ff->prev_pos = current_pos;
            ret = feedforward_update_delta(ff, (float)delta);
        }
    }

    return ret;
}
