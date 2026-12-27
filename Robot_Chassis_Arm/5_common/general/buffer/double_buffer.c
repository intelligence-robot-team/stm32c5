/*!
 * @file    double_buffer.c
 * @brief   通用双缓冲实现：写入固定槽、读取时交换下标取最新一帧。
 */

#include "double_buffer.h"
#include <stddef.h>
#include <string.h>

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 绑定元素存储区并复位为读 0 号槽、写 1 号槽、无新帧，参数非法时把存储区置空。
 */
void DoubleBuffer_Init(DoubleBuffer_t *self, void *storage, uint16_t elem_size) {
	/* 1：检查实例指针 */
	if (self == NULL) {
		return;
	}

	/* 2：记录存储区参数，复位为读 0 号槽、写 1 号槽、无新帧 */
	self->storage = (uint8_t *)storage;
	self->elem_size = elem_size;
	self->read_idx = 0U;
	self->write_idx = 1U;
	self->new_frame_pending = false;

	/* 3：存储区为空或元素大小为 0 时视为无效，置空存储区使后续 Push/Read 不做任何事 */
	if ((storage == NULL) || (elem_size == 0U)) {
		self->storage = NULL;
	}
}

/*!
 * @brief 把元素拷贝到 write_idx 槽，整元素写完后才置位新帧标志。
 */
void DoubleBuffer_Push(DoubleBuffer_t *self, const void *elem) {
	/* 1：检查实例、元素指针与存储区是否有效 */
	if ((self == NULL) || (elem == NULL) || (self->storage == NULL)) {
		return;
	}

	/* 2：写入 write_idx 槽并标记有新帧未读 */
	memcpy(&self->storage[(size_t)self->write_idx * self->elem_size], elem, self->elem_size);
	self->new_frame_pending = true;
}

/*!
 * @brief 有新帧时交换读写下标、清除新帧标志，并把新 read_idx 槽的元素拷贝到 out。
 */
bool DoubleBuffer_Read(DoubleBuffer_t *self, void *out) {
	uint8_t idx;

	/* 1：检查实例、输出指针与存储区是否有效 */
	if ((self == NULL) || (out == NULL) || (self->storage == NULL)) {
		return false;
	}

	/* 2：没有新帧时返回 false，不交换下标 */
	if (!self->new_frame_pending) {
		return false;
	}

	/* 3：交换读写下标：读取侧用新的 read_idx，写入侧继续写旧的 read_idx 槽，并清除新帧标志 */
	idx = self->read_idx;
	self->read_idx = self->write_idx;
	self->write_idx = idx;
	self->new_frame_pending = false;

	/* 4：把新 read_idx 槽的整元素拷贝到 out */
	memcpy(out, &self->storage[(size_t)self->read_idx * self->elem_size], self->elem_size);
	return true;
}
