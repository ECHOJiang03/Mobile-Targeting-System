/**
 * @file    common_str.c
 * @brief   轻量数值转字符串公共工具实现（无 printf 依赖）
 */
#include "common_str.h"

/* 无符号 32 位整数转十进制字符串并返回长度 */
static bool u32_to_str_internal(uint32_t val, char *p_out, uint16_t size, uint16_t *p_len)
{
    bool result = false;

    if ((p_out != NULL) && (p_len != NULL) && (size > 0U))
    {
        if (val == 0U)
        {
            if (size >= 2U)
            {
                p_out[0] = '0';
                p_out[1] = '\0';
                *p_len = 1U;
                result = true;
            }
        }
        else
        {
            char tmp[10];
            uint8_t i = 0U;

            while ((val > 0U) && (i < (uint8_t)sizeof(tmp)))
            {
                tmp[i++] = (char)((val % 10U) + '0');
                val /= 10U;
            }

            if ((uint16_t)(i + 1U) <= size)
            {
                for (uint8_t j = 0U; j < i; j++)
                    p_out[j] = tmp[i - 1U - j];

                p_out[i] = '\0';
                *p_len = (uint16_t)i;
                result = true;
            }
        }
    }

    return result;
}

/* 无符号 32 位整数转字符串 */
bool common_uint_to_str(uint32_t val, char *p_out, uint16_t size)
{
    bool result = false;

    if (p_out != NULL)
    {
        uint16_t len = 0U;
        p_out[0] = '\0';
        result = u32_to_str_internal(val, p_out, size, &len);
    }

    return result;
}

/* 有符号 32 位整数转字符串 */
bool common_int_to_str(int32_t val, char *p_out, uint16_t size)
{
    bool result = false;

    if ((p_out != NULL) && (size >= 2U))
    {
        uint16_t len = 0U;
        p_out[0] = '\0';

        if (val >= 0)
            result = u32_to_str_internal((uint32_t)val, p_out, size, &len);
        else
        {
            uint32_t abs_val = (uint32_t)(-(int64_t)val);
            p_out[0] = '-';
            result = u32_to_str_internal(abs_val, &p_out[1], (uint16_t)(size - 1U), &len);
        }
    }

    return result;
}

/* 浮点数按固定小数精度转字符串 */
bool common_float_to_str(float val, char *p_out, uint16_t size)
{
    bool result = false;

    if ((p_out != NULL) && (size >= 10U))
    {
        uint16_t idx = 0U;
        uint16_t len = 0U;
        float f_abs = (val < 0.0f) ? (-val) : val;
        uint32_t scale = 1U;
        uint32_t int_part;
        uint32_t frac_part;

        p_out[0] = '\0';
        if (val < 0.0f)
            p_out[idx++] = '-';

        for (uint8_t i = 0U; i < COMMON_STR_FLOAT_PRECISION; i++)
            scale *= 10U;

        int_part = (uint32_t)f_abs;
        frac_part = (uint32_t)((f_abs - (float)int_part) * (float)scale + 0.5f);
        if (frac_part >= scale)
        {
            int_part += 1U;
            frac_part = 0U;
        }

        if (u32_to_str_internal(int_part, &p_out[idx], (uint16_t)(size - idx), &len))
        {
            idx = (uint16_t)(idx + len);
            if ((uint16_t)(idx + COMMON_STR_FLOAT_PRECISION + 2U) <= size)
            {
                p_out[idx++] = '.';
                for (uint8_t i = 0U; i < COMMON_STR_FLOAT_PRECISION; i++)
                {
                    uint32_t sub_scale = 1U;
                    for (uint8_t k = 0U; k < (COMMON_STR_FLOAT_PRECISION - 1U - i); k++)
                        sub_scale *= 10U;
                    p_out[idx++] = (char)(((frac_part / sub_scale) % 10U) + '0');
                }
                p_out[idx] = '\0';
                result = true;
            }
        }
    }

    return result;
}
