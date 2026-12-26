/*!
 * @file    ring_buffer.c
 * @brief   通用环形缓冲区实现：定长元素队列与连续字节流的入队/出队。
 */

#include "ring_buffer.h"
#include <stddef.h>
#include <string.h>

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 绑定元素存储区并复位队列下标与计数，参数非法时把存储区置空。
 */
void RingBuffer_Init(RingBuffer_t *self, void *storage, uint16_t elem_size, uint16_t capacity) {
	/* 1：检查实例指针 */
	if (self == NULL) {
		return;
	}

	/* 2：记录存储区参数，并复位读写下标、元素计数与丢弃计数 */
	self->storage = (uint8_t *)storage;
	self->elem_size = elem_size;
	self->capacity = capacity;
	self->head = 0U;
	self->tail = 0U;
	self->count = 0U;
	self->dropped = 0U;

	/* 3：存储区为空或尺寸参数为 0 时视为无效，置空存储区使后续 Push/Pop 直接返回 false */
	if ((storage == NULL) || (elem_size == 0U) || (capacity == 0U)) {
		self->storage = NULL;
	}
}

/*!
 * @brief 队列未满时把元素拷贝到 head 位置并前移 head、递增计数，已满则计一次丢弃。
 */
bool RingBuffer_Push(RingBuffer_t *self, const void *elem) {
	/* 1：检查实例、元素指针与存储区是否有效 */
	if ((self == NULL) || (elem == NULL) || (self->storage == NULL)) {
		return false;
	}

	/* 2：队列已满时不覆盖旧元素，只递增丢弃计数 */
	if (self->count >= self->capacity) {
		self->dropped++;
		return false;
	}

	/* 3：把元素拷贝到 head 位置，head 取模回绕，元素计数加一 */
	memcpy(&self->storage[(size_t)self->head * self->elem_size], elem, self->elem_size);
	self->head = (uint16_t)((self->head + 1U) % self->capacity);
	self->count++;
	return true;
}

/*!
 * @brief 队列非空时把 tail 位置的元素拷贝到 out 并前移 tail、递减计数。
 */
bool RingBuffer_Pop(RingBuffer_t *self, void *out) {
	/* 1：检查实例、输出指针与存储区是否有效 */
	if ((self == NULL) || (out == NULL) || (self->storage == NULL)) {
		return false;
	}

	/* 2：队列为空时没有可读元素 */
	if (self->count == 0U) {
		return false;
	}

	/* 3：把 tail 位置的元素拷贝到 out，tail 取模回绕，元素计数减一 */
	memcpy(out, &self->storage[(size_t)self->tail * self->elem_size], self->elem_size);
	self->tail = (uint16_t)((self->tail + 1U) % self->capacity);
	self->count--;
	return true;
}

/*!
 * @brief 返回当前元素个数，实例为空时返回 0。
 */
uint16_t RingBuffer_Count(const RingBuffer_t *self) {
	return (self == NULL) ? 0U : self->count;
}

/*!
 * @brief 绑定字节存储区、由 2 的幂容量计算掩码并复位计数，参数非法时把缓冲区置为无效。
 */
void ByteRingBuffer_Init(ByteRingBuffer_t *self, void *storage, uint32_t capacity) {
	/* 1：检查实例指针 */
	if (self == NULL) {
		return;
	}

	/* 2：记录存储区与容量，计算环形掩码，并复位读写计数与丢弃字节计数 */
	self->storage = (uint8_t *)storage;
	self->capacity = capacity;
	self->mask = capacity - 1U;
	self->head = 0U;
	self->tail = 0U;
	self->dropped_bytes = 0U;

	/* 3：存储区为空、容量为 0 或容量不是 2 的幂时，把缓冲区置为无效 */
	if ((storage == NULL) || (capacity == 0U) || ((capacity & (capacity - 1U)) != 0U)) {
		self->storage = NULL;
		self->capacity = 0U;
		self->mask = 0U;
	}
}

/*!
 * @brief 按 head/tail 快照计算可写空间，截断放不下的字节后分一段或两段拷贝并前移 head。
 */
uint32_t ByteRingBuffer_Push(ByteRingBuffer_t *self, const uint8_t *data, uint32_t len) {
	uint32_t head;
	uint32_t tail;
	uint32_t free_space;
	uint32_t idx;
	uint32_t first;

	/* 1：检查实例、存储区、数据指针与写入长度 */
	if ((self == NULL) || (self->storage == NULL) || (data == NULL) || (len == 0U)) {
		return 0U;
	}

	/* 2：取读写计数快照，用无符号差计算剩余可写空间（自动处理计数回绕） */
	head = self->head; /* 写计数快照：只有生产者会修改 head */
	tail = self->tail; /* 读计数快照：由消费者更新 */
	free_space = self->capacity - (head - tail);

	/* 3：放不下的字节直接丢弃并累加到丢弃计数，没有可写字节时返回 0 */
	if (len > free_space) {
		self->dropped_bytes += (len - free_space);
		len = free_space;
	}
	if (len == 0U) {
		return 0U;
	}

	/* 4：由 head 与掩码得到环形下标，先写从 idx 到存储区末尾的连续一段 */
	idx = head & self->mask;
	first = self->capacity - idx;
	if (first > len) {
		first = len;
	}
	memcpy(&self->storage[idx], data, first);
	if (len > first) {
		/* 跨过末尾：第二段从 storage[0] 继续 */
		memcpy(self->storage, data + first, len - first);
	}

	/* 5：前移写计数并返回实际写入字节数 */
	self->head = head + len;
	return len;
}

/*!
 * @brief 按 head/tail 快照计算可读数据，截断到 max_len 后分一段或两段拷贝到 out 并前移 tail。
 */
uint32_t ByteRingBuffer_Pop(ByteRingBuffer_t *self, uint8_t *out, uint32_t max_len) {
	uint32_t tail;
	uint32_t available;
	uint32_t len;
	uint32_t idx;
	uint32_t first;

	/* 1：检查实例、存储区、输出指针与最大读取长度 */
	if ((self == NULL) || (self->storage == NULL) || (out == NULL) || (max_len == 0U)) {
		return 0U;
	}

	/* 2：取读写计数快照，用无符号差计算可读字节数，并截断到 max_len */
	tail = self->tail;
	available = self->head - tail;
	len = (max_len < available) ? max_len : available;
	if (len == 0U) {
		return 0U;
	}

	/* 3：由 tail 与掩码得到环形下标，先读从 idx 到存储区末尾的连续一段 */
	idx = tail & self->mask;
	first = self->capacity - idx;
	if (first > len) {
		first = len;
	}
	memcpy(out, &self->storage[idx], first);
	if (len > first) {
		/* 跨过末尾：第二段从 storage[0] 继续 */
		memcpy(out + first, self->storage, len - first);
	}

	/* 4：前移读计数并返回实际读出字节数 */
	self->tail = tail + len;
	return len;
}

/*!
 * @brief 返回当前未读字节数，实例为空时返回 0。
 */
uint32_t ByteRingBuffer_Count(const ByteRingBuffer_t *self) {
	return (self == NULL) ? 0U : (self->head - self->tail);
}

/*!
 * @brief 返回当前剩余可写字节数，实例为空或存储区无效时返回 0。
 */
uint32_t ByteRingBuffer_Free(const ByteRingBuffer_t *self) {
	if ((self == NULL) || (self->storage == NULL)) {
		return 0U;
	}
	return self->capacity - (self->head - self->tail);
}
