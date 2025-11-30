#ifndef __RING_BUFFER_H
#define __RING_BUFFER_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

// 环形缓冲区结构体（对外隐藏实现细节）
typedef struct {
    uint8_t *buffer;       // 缓冲区数据指针
    uint16_t size;         // 缓冲区总大小（建议为2的幂，优化取模运算）
    volatile uint16_t head; // 写入指针（生产者）
    volatile uint16_t tail; // 读取指针（消费者）
    bool is_overwrite;     // 满时是否覆盖旧数据（true：覆盖；false：不写入）
} RingBuffer_st;

// 初始化环形缓冲区
bool RingBuffer_Init(RingBuffer_st *rb, uint8_t *buf, uint16_t size, bool overwrite);

// 写入一个字节
bool RingBuffer_WriteByte(RingBuffer_st *rb, uint8_t data);

// 写入多个字节
uint16_t RingBuffer_Write(RingBuffer_st *rb, const uint8_t *data, uint16_t len);

// 读取一个字节（data为输出参数，返回是否读取成功）
bool RingBuffer_ReadByte(RingBuffer_st *rb, uint8_t *data);

// 读取多个字节（最多读取len个，返回实际读取长度）
uint16_t RingBuffer_Read(RingBuffer_st *rb, uint8_t *buf, uint16_t len);

// 获取当前数据长度
uint16_t RingBuffer_GetLength(RingBuffer_st *rb);

// 清空缓冲区
void RingBuffer_Clear(RingBuffer_st *rb);

// 判断缓冲区是否为空
bool RingBuffer_IsEmpty(RingBuffer_st *rb);

// 判断缓冲区是否为满
bool RingBuffer_IsFull(RingBuffer_st *rb);

#endif // __RING_BUFFER_H