/**
 * @file    ring_buffer.h
 * @brief   通用无锁 SPSC（单生产者-单消费者）环形字节缓冲区
 *
 * 适用于 UART DMA/ISR 写入 + RTOS 任务读取场景：
 * - 容量须为 2 的幂次，采用位掩码索引；
 * - 读写均使用最多 2 次 memcpy 整块搬运；
 * - 借助 __DMB() 内存屏障保证无锁并发一致性，满缓冲时丢弃新字节并累计溢出计数。
 */
#ifndef MTS_RING_BUFFER_H
#define MTS_RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint8_t *buf;
    uint16_t mask;
    uint16_t capacity;
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t overflow_count;
} ring_buffer_t;

bool ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, uint16_t capacity_pow2);
void ring_buffer_reset(ring_buffer_t *rb);
uint16_t ring_buffer_used(const ring_buffer_t *rb);
uint16_t ring_buffer_free(const ring_buffer_t *rb);
uint16_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, uint16_t len);
uint16_t ring_buffer_read(ring_buffer_t *rb, uint8_t *out, uint16_t max_len);

#endif /* MTS_RING_BUFFER_H */
