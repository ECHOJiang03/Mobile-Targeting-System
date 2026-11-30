/**
 * @file    common_checksum.c
 * @brief   通用字节流 XOR 校验实现
 */
#include "common_checksum.h"
#include <stddef.h>

/* 计算缓冲区逐字节异或校验值 */
uint8_t common_checksum_xor_u8(const uint8_t *data, uint16_t len)
{
    uint8_t checksum = 0U;

    if ((data != NULL) && (len > 0U))
        for (uint16_t i = 0U; i < len; i++)
            checksum ^= data[i];

    return checksum;
}
