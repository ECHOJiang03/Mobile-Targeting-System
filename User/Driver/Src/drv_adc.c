/**
 * @file    drv_adc.c
 * @brief   ADC 底层采样驱动封装（单次转换与多次均值滤波）
 */
#include "drv_adc.h"

/* 执行一次 ADC 轮询转换并读取 12 位原始值 */
bool drv_adc_read_raw(ADC_HandleTypeDef *hadc, uint16_t *out_raw)
{
    bool ok = false;

    if ((hadc != NULL) && (out_raw != NULL))
    {
        if (HAL_ADC_Start(hadc) == HAL_OK)
        {
            if (HAL_ADC_PollForConversion(hadc, DRV_ADC_TIMEOUT_MS) == HAL_OK)
            {
                *out_raw = (uint16_t)HAL_ADC_GetValue(hadc);
                ok = true;
            }
            (void)HAL_ADC_Stop(hadc);
        }
    }

    return ok;
}

/* 连续多次采样并输出原始均值 */
bool drv_adc_read_raw_avg(ADC_HandleTypeDef *hadc, uint8_t sample_cnt, uint16_t *out_raw_avg)
{
    bool ok = false;

    if ((hadc != NULL) && (out_raw_avg != NULL) && (sample_cnt > 0U))
    {
        uint32_t sum = 0U;
        uint16_t raw_temp = 0U;
        bool all_ok = true;

        for (uint8_t i = 0U; all_ok && (i < sample_cnt); i++)
        {
            if (drv_adc_read_raw(hadc, &raw_temp))
                sum += (uint32_t)raw_temp;
            else
                all_ok = false;
        }

        if (all_ok)
        {
            *out_raw_avg = (uint16_t)(sum / (uint32_t)sample_cnt);
            ok = true;
        }
    }

    return ok;
}
