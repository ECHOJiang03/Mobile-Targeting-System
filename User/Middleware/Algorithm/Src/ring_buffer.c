/**
 * @file    ring_buffer.c
 * @brief   通用无锁 SPSC 环形字节缓冲区实现
 */
#include "ring_buffer.h"
#include "cmsis_compiler.h"
#include <stddef.h>
#include <string.h>

/* 判断容量是否为大于等于 2 的 2 的幂次 */
static bool is_power_of_two(uint16_t n)
{
    return (n >= 2U) && ((n & (uint16_t)(n - 1U)) == 0U);
}

/* 初始化环形缓冲区并绑定外部存储空间 */
bool ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, uint16_t capacity_pow2)
{
    bool ret = false;

    if ((rb != NULL) && (storage != NULL) && is_power_of_two(capacity_pow2))
    {
        rb->buf = storage;
        rb->capacity = capacity_pow2;
        rb->mask = (uint16_t)(capacity_pow2 - 1U);
        rb->head = 0U;
        rb->tail = 0U;
        rb->overflow_count = 0U;
        ret = true;
    }

    return ret;
}

/* 清空读写指针与溢出计数 */
void ring_buffer_reset(ring_buffer_t *rb)
{
    if (rb != NULL)
    {
        rb->head = 0U;
        rb->tail = 0U;
        rb->overflow_count = 0U;
    }
}

/* 查询当前已缓存字节数 */
uint16_t ring_buffer_used(const ring_buffer_t *rb)
{
    uint16_t used = 0U;

    if ((rb != NULL) && (rb->buf != NULL))
        used = (uint16_t)(rb->head - rb->tail);

    return used;
}

/* 查询当前剩余可用空间（字节） */
uint16_t ring_buffer_free(const ring_buffer_t *rb)
{
    uint16_t free_space = 0U;

    if ((rb != NULL) && (rb->buf != NULL))
        free_space = (uint16_t)(rb->capacity - ring_buffer_used(rb));

    return free_space;
}

/* 生产者整块写入（最多两次 memcpy 处理回绕，满时丢弃新数据并计数） */
uint16_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, uint16_t len)
{
    uint16_t to_write = 0U;

    if ((rb != NULL) && (rb->buf != NULL) && (data != NULL) && (len > 0U))
    {
        uint16_t free_space = (uint16_t)(rb->capacity - (uint16_t)(rb->head - rb->tail));

        if (len > free_space)
        {
            rb->overflow_count += (uint32_t)(len - free_space);
            to_write = free_space;
        }
        else
            to_write = len;

        if (to_write > 0U)
        {
            uint16_t head_idx = rb->head & rb->mask;
            uint16_t first_chunk = (uint16_t)(rb->capacity - head_idx);

            if (first_chunk > to_write)
                first_chunk = to_write;

            memcpy(&rb->buf[head_idx], data, first_chunk);
            if (to_write > first_chunk)
                memcpy(&rb->buf[0], data + first_chunk, (size_t)(to_write - first_chunk));

            /* 保证数据落盘后再发布写索引，供消费端无锁读取 */
            __DMB();
            rb->head = (uint16_t)(rb->head + to_write);
        }
    }

    return to_write;
}

/* 消费者整块读取（最多两次 memcpy 处理回绕） */
uint16_t ring_buffer_read(ring_buffer_t *rb, uint8_t *out, uint16_t max_len)
{
    uint16_t to_read = 0U;

    if ((rb != NULL) && (rb->buf != NULL) && (out != NULL) && (max_len > 0U))
    {
        uint16_t used = (uint16_t)(rb->head - rb->tail);
        to_read = (max_len < used) ? max_len : used;

        if (to_read > 0U)
        {
            uint16_t tail_idx;
            uint16_t first_chunk;

            __DMB();
            tail_idx = rb->tail & rb->mask;
            first_chunk = (uint16_t)(rb->capacity - tail_idx);

            if (first_chunk > to_read)
                first_chunk = to_read;

            memcpy(out, &rb->buf[tail_idx], first_chunk);
            if (to_read > first_chunk)
                memcpy(out + first_chunk, &rb->buf[0], (size_t)(to_read - first_chunk));

            __DMB();
            rb->tail = (uint16_t)(rb->tail + to_read);
        }
    }

    return to_read;
}
