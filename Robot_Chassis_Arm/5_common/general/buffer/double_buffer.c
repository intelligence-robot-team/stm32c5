/**
 ******************************************************************************
 * @file    double_buffer.c
 * @brief   通用双缓冲实现。
 ******************************************************************************
 */

#include "double_buffer.h"
#include <stddef.h>
#include <string.h>

void DoubleBuffer_Init(DoubleBuffer *self, void *storage, uint16_t elem_size)
{
    if (self == NULL)
    {
        return;
    }

    self->storage   = (uint8_t *)storage;
    self->elem_size = elem_size;
    self->read_idx  = 0U;
    self->write_idx = 1U;
    self->new_frame_pending = false;

    if ((storage == NULL) || (elem_size == 0U))
    {
        self->storage = NULL;
    }
}

void DoubleBuffer_Push(DoubleBuffer *self, const void *elem)
{
    if ((self == NULL) || (elem == NULL) || (self->storage == NULL))
    {
        return;
    }

    memcpy(&self->storage[(size_t)self->write_idx * self->elem_size], elem, self->elem_size);
    self->new_frame_pending = true;
}

bool DoubleBuffer_Read(DoubleBuffer *self, void *out)
{
    uint8_t idx;

    if ((self == NULL) || (out == NULL) || (self->storage == NULL))
    {
        return false;
    }
    if (!self->new_frame_pending)
    {
        return false;
    }

    /* 交换读写下标：读取侧用新 read_idx，写者继续写旧 read_idx 槽 */
    idx                     = self->read_idx;
    self->read_idx          = self->write_idx;
    self->write_idx         = idx;
    self->new_frame_pending = false;

    memcpy(out, &self->storage[(size_t)self->read_idx * self->elem_size], self->elem_size);
    return true;
}
