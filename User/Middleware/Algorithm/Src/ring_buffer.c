/**
 * @file    ring_buffer.c
 * @brief   通用无锁 SPSC 环形字节缓冲区实现
 */
#include "ring_buffer.h"
#include "cmsis_compiler.h"
#include <stddef.h>
#include <string.h>

static bool is_power_of_two(uint16_t n)
{
    return (n >= 2U) && ((n & (uint16_t)(n - 1U)) == 0U);
}

bool ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, uint16_t capacity_pow2)
{
    if ((rb == NULL) || (storage == NULL) || !is_power_of_two(capacity_pow2))
    {
        return false;
    }

    rb->buf = storage;
    rb->capacity = capacity_pow2;
    rb->mask = (uint16_t)(capacity_pow2 - 1U);
    rb->head = 0U;
    rb->tail = 0U;
    rb->overflow_count = 0U;
    return true;
}

void ring_buffer_reset(ring_buffer_t *rb)
{
    if (rb == NULL)
    {
        return;
    }

    rb->head = 0U;
    rb->tail = 0U;
    rb->overflow_count = 0U;
}

uint16_t ring_buffer_used(const ring_buffer_t *rb)
{
    if ((rb == NULL) || (rb->buf == NULL))
    {
        return 0U;
    }
    return (uint16_t)(rb->head - rb->tail);
}

uint16_t ring_buffer_free(const ring_buffer_t *rb)
{
    if ((rb == NULL) || (rb->buf == NULL))
    {
        return 0U;
    }
    return (uint16_t)(rb->capacity - ring_buffer_used(rb));
}

uint16_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, uint16_t len)
{
    uint16_t free_space;
    uint16_t to_write;
    uint16_t head_idx;
    uint16_t first_chunk;

    if ((rb == NULL) || (rb->buf == NULL) || (data == NULL) || (len == 0U))
    {
        return 0U;
    }

    free_space = (uint16_t)(rb->capacity - (uint16_t)(rb->head - rb->tail));
    if (len > free_space)
    {
        rb->overflow_count += (uint32_t)(len - free_space);
        to_write = free_space;
    }
    else
    {
        to_write = len;
    }

    if (to_write == 0U)
    {
        return 0U;
    }

    head_idx = rb->head & rb->mask;
    first_chunk = (uint16_t)(rb->capacity - head_idx);
    if (first_chunk > to_write)
    {
        first_chunk = to_write;
    }

    memcpy(&rb->buf[head_idx], data, first_chunk);
    if (to_write > first_chunk)
    {
        memcpy(&rb->buf[0], data + first_chunk, (size_t)(to_write - first_chunk));
    }

    __DMB();
    rb->head = (uint16_t)(rb->head + to_write);
    return to_write;
}

uint16_t ring_buffer_read(ring_buffer_t *rb, uint8_t *out, uint16_t max_len)
{
    uint16_t used;
    uint16_t to_read;
    uint16_t tail_idx;
    uint16_t first_chunk;

    if ((rb == NULL) || (rb->buf == NULL) || (out == NULL) || (max_len == 0U))
    {
        return 0U;
    }

    used = (uint16_t)(rb->head - rb->tail);
    to_read = (max_len < used) ? max_len : used;
    if (to_read == 0U)
    {
        return 0U;
    }

    __DMB();
    tail_idx = rb->tail & rb->mask;
    first_chunk = (uint16_t)(rb->capacity - tail_idx);
    if (first_chunk > to_read)
    {
        first_chunk = to_read;
    }

    memcpy(out, &rb->buf[tail_idx], first_chunk);
    if (to_read > first_chunk)
    {
        memcpy(out + first_chunk, &rb->buf[0], (size_t)(to_read - first_chunk));
    }

    __DMB();
    rb->tail = (uint16_t)(rb->tail + to_read);
    return to_read;
}
