/**
 * @file    feedforward.h
 * @brief   一阶低通平滑前馈补偿器接口（用于移动打靶云台前馈控制）
 */
#ifndef MTS_FEEDFORWARD_H
#define MTS_FEEDFORWARD_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float gain_k;        /* 前馈增益系数（输入差分 -> 输出控制量） */
    float max_out;       /* 输出幅值限幅（正值，对称限幅 [-max_out, +max_out]） */
    float lpf_alpha;     /* 一阶低通滤波系数 (0, 1]，1.0 表示无滤波 */
    bool inited;         /* 首帧基线是否已建立 */
    int64_t prev_pos;    /* 上一周期累计位置（如底盘编码器累计值） */
    float filtered_out;  /* 滤波后的前馈输出 */
} feedforward_t;

void feedforward_init(feedforward_t *ff, float gain_k, float max_out, float lpf_alpha);
void feedforward_reset(feedforward_t *ff);
float feedforward_update_pos(feedforward_t *ff, int64_t current_pos);
float feedforward_update_delta(feedforward_t *ff, float delta);

#endif /* MTS_FEEDFORWARD_H */
