#include "ring_buffer.h"

// 初始化环形缓冲区
bool RingBuffer_Init(RingBuffer_st *rb, uint8_t *buf, uint16_t size, bool overwrite) {
    if (rb == NULL || buf == NULL || size == 0) {
        return false; // 参数无效
    }
    rb->buffer = buf;
    rb->size = size;
    rb->head = 0;
    rb->tail = 0;
    rb->is_overwrite = overwrite;
    return true;
}

// 计算缓冲区当前数据长度
static uint16_t RingBuffer_GetLength_Internal(RingBuffer_st *rb) {
    return (rb->head - rb->tail + rb->size) % rb->size;
}

// 判断缓冲区是否为满
static bool RingBuffer_IsFull_Internal(RingBuffer_st *rb) {
    return RingBuffer_GetLength_Internal(rb) == (rb->size - 1);
}

// 写入一个字节
bool RingBuffer_WriteByte(RingBuffer_st *rb, uint8_t data) {
    if (rb == NULL) return false;

    // 若缓冲区满且不允许覆盖，则返回失败
    if (RingBuffer_IsFull_Internal(rb) && !rb->is_overwrite) {
        return false;
    }

    // 若满且允许覆盖，则移动tail指针（丢弃最旧数据）
    if (RingBuffer_IsFull_Internal(rb) && rb->is_overwrite) {
        rb->tail = (rb->tail + 1) % rb->size;
    }

    // 写入数据并移动head指针
    rb->buffer[rb->head] = data;
    rb->head = (rb->head + 1) % rb->size;
    return true;
}

// 写入多个字节（返回实际写入长度）
uint16_t RingBuffer_Write(RingBuffer_st *rb, const uint8_t *data, uint16_t len) {
    if (rb == NULL || data == NULL || len == 0) {
        return 0;
    }

    uint16_t written = 0;
    for (uint16_t i = 0; i < len; i++) {
        if (RingBuffer_WriteByte(rb, data[i])) {
            written++;
        } else {
            break; // 写入失败（缓冲区满且不覆盖）
        }
    }
    return written;
}

// 读取一个字节
bool RingBuffer_ReadByte(RingBuffer_st *rb, uint8_t *data) {
    if (rb == NULL || data == NULL || RingBuffer_IsEmpty(rb)) {
        return false;
    }

    *data = rb->buffer[rb->tail];
    rb->tail = (rb->tail + 1) % rb->size;
    return true;
}

// 读取多个字节（返回实际读取长度）
uint16_t RingBuffer_Read(RingBuffer_st *rb, uint8_t *buf, uint16_t len) {
    if (rb == NULL || buf == NULL || len == 0) {
        return 0;
    }

    uint16_t read_len = 0;
    uint16_t available = RingBuffer_GetLength(rb);
    read_len = (len < available) ? len : available;

    if (read_len == 0) {
        return 0;
    }

    // 分两种情况处理：数据未跨缓冲区边界 / 跨边界
    if (rb->tail + read_len <= rb->size) {
        // 连续内存，直接拷贝
        memcpy(buf, &rb->buffer[rb->tail], read_len);
        rb->tail += read_len;
    } else {
        // 跨边界，分两段拷贝
        uint16_t part1 = rb->size - rb->tail; // 从tail到缓冲区末尾的长度
        uint16_t part2 = read_len - part1;    // 剩余长度
        memcpy(buf, &rb->buffer[rb->tail], part1);
        memcpy(buf + part1, rb->buffer, part2);
        rb->tail = part2; // 移动tail到第二段结束位置
    }

    return read_len;
}

// 获取当前数据长度（对外接口）
uint16_t RingBuffer_GetLength(RingBuffer_st *rb) {
    if (rb == NULL) return 0;
    return RingBuffer_GetLength_Internal(rb);
}

// 清空缓冲区
void RingBuffer_Clear(RingBuffer_st *rb) {
    if (rb == NULL) return;
    rb->head = 0;
    rb->tail = 0;
}

// 判断缓冲区是否为空
bool RingBuffer_IsEmpty(RingBuffer_st *rb) {
    if (rb == NULL) return true;
    return (rb->head == rb->tail);
}

// 判断缓冲区是否为满
bool RingBuffer_IsFull(RingBuffer_st *rb) {
    if (rb == NULL) return false;
    return RingBuffer_IsFull_Internal(rb);
}