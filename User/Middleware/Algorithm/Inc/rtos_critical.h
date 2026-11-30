/**
 * @file    rtos_critical.h
 * @brief   FreeRTOS 感知的临界区保护封装（基于 BASEPRI，自动适配中断态与任务态）
 */
#ifndef MTS_RTOS_CRITICAL_H
#define MTS_RTOS_CRITICAL_H

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_compiler.h"
#include <stdint.h>

typedef struct
{
    uint32_t saved_mask;
    uint8_t in_isr;
} rtos_crit_state_t;

static inline rtos_crit_state_t rtos_critical_enter(void)
{
    rtos_crit_state_t st;

    if (__get_IPSR() != 0U)
    {
        st.in_isr = 1U;
        st.saved_mask = (uint32_t)taskENTER_CRITICAL_FROM_ISR();
    }
    else
    {
        st.in_isr = 0U;
        st.saved_mask = 0U;
        taskENTER_CRITICAL();
    }
    return st;
}

static inline void rtos_critical_exit(rtos_crit_state_t st)
{
    if (st.in_isr != 0U)
    {
        taskEXIT_CRITICAL_FROM_ISR((UBaseType_t)st.saved_mask);
    }
    else
    {
        taskEXIT_CRITICAL();
    }
}

#endif /* MTS_RTOS_CRITICAL_H */
