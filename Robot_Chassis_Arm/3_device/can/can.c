/*!
 * @file    can.c
 * @brief   CAN 驱动抽象实现：HAL FDCAN 发送、订阅槽位管理与单缓冲/双缓冲/环形缓冲接收。
 *
 * 发送：Can_Write 组 HAL FDCAN 发送头，关中断后调用 HAL_FDCAN_ReqTransmitMsgFromFIFOQ。
 * 接收：中断侧 Can_Push_Rx_Frame 把 HAL 回调拿到的数据规范化成 CanFrame_t，按槽位的
 * ID 掩码、帧格式、数据长度三级过滤后写入该槽位的缓冲区；任务侧 Can_Read 在关中断临界区内取帧。
 * 所有与中断共享的槽位访问都夹在 can_irq_save/can_irq_restore 之间，临界区只覆盖必要的拷贝。
 */

#include "can.h"
#include <string.h>

/*================================================= 宏定义 =================================================*/
#define CAN_STD_ID_MAX (0x7FFUL)      /*!< 标准帧 ID 最大值（11 位）。 */
#define CAN_EXT_ID_MAX (0x1FFFFFFFUL) /*!< 扩展帧 ID 最大值（29 位）。 */
#define CAN_EXT_MODE_ANY (2U) /*!< 订阅时 ext_mode 取此值表示标准帧与扩展帧都接收。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 保存当前 PRIMASK 并关闭全局中断，作为与接收中断互斥的短临界区入口。
 */
static uint32_t can_irq_save(void) {
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	return primask;
}

/*!
 * @brief 恢复进入临界区前的 PRIMASK，支持临界区嵌套。
 */
static void can_irq_restore(uint32_t primask) {
	__set_PRIMASK(primask);
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验帧格式后组 HAL FDCAN 发送头，在临界区内提交发送请求。
 */
error_code_m Can_Write(Can_t *self, const CanFrame_t *frame) {
	hal_fdcan_tx_header_t header;
	uint32_t primask;
	hal_status_t status;

	/* 1：检查实例、帧指针与 HAL 句柄 */
	if ((self == NULL) || (frame == NULL)) {
		return ERR_PARAM;
	}
	if (self->hfdcan == NULL) {
		return ERR_STATE;
	}

	/* 2：检查帧格式：扩展标志只能是 0/1，长度不超过经典 CAN 上限，ID 不超出所选格式的位数 */
	if ((frame->extended > 1U) || (frame->len > CAN_DATA_MAX)) {
		return ERR_PARAM;
	}
	if ((frame->extended != 0U) ? (frame->id > CAN_EXT_ID_MAX) : (frame->id > CAN_STD_ID_MAX)) {
		return ERR_PARAM;
	}

	/* 3：组发送头：经典 CAN 数据帧，数据长度码直接取数据字节数，不进发送事件 FIFO */
	header.d64 = 0U;
	header.b.identifier = frame->id;
	header.b.identifier_type =
	    (frame->extended != 0U) ? HAL_FDCAN_ID_EXTENDED : HAL_FDCAN_ID_STANDARD;
	header.b.frame_type = HAL_FDCAN_FRAME_DATA;
	header.b.frame_format = HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
	header.b.bit_rate_switch = HAL_FDCAN_BIT_RATE_SWITCH_OFF;
	header.b.data_length = (hal_fdcan_data_length_code_t)frame->len;
	header.b.event_fifo_control = HAL_FDCAN_TX_EVENTS_FIFO_DISCARD;

	/* 4：关中断后向 HAL 发送 FIFO 提交请求，退出临界区再把 HAL 状态映射为错误码 */
	primask = can_irq_save();
	status = HAL_FDCAN_ReqTransmitMsgFromFIFOQ(self->hfdcan, &header, frame->data);
	can_irq_restore(primask);

	return (status == HAL_OK) ? ERR_NONE : ERR_FAIL;
}

/*!
 * @brief 按槽位的缓冲模式在临界区内取出一帧，没有新帧返回 ERR_NO_DATA。
 */
error_code_m Can_Read(Can_t *self, uint8_t slot, CanFrame_t *out) {
	CanRxSlot_t *s;
	uint32_t primask;
	bool ok;

	/* 1：检查实例、输出指针与槽位号范围 */
	if ((self == NULL) || (out == NULL) || (slot >= CAN_RX_SLOT_MAX)) {
		return ERR_PARAM;
	}
	if (self->hfdcan == NULL) {
		return ERR_STATE;
	}

	/* 2：定位槽位并确认已分配 */
	s = &self->rx[slot];
	if (s->used == 0U) {
		return ERR_STATE;
	}

	/* 3：单缓冲模式：有新帧则拷出最新一帧并清除 fresh 标志 */
	if (s->mode == CAN_RX_MODE_SINGLE) {
		primask = can_irq_save();
		ok = s->buf.single.fresh;
		if (ok) {
			*out = s->buf.single.frame;
			s->buf.single.fresh = false;
		}
		can_irq_restore(primask);
		return ok ? ERR_NONE : ERR_NO_DATA;
	}

	/* 4：双缓冲模式：交换读写下标并拷出最新一帧 */
	if (s->mode == CAN_RX_MODE_DOUBLE) {
		primask = can_irq_save();
		ok = DoubleBuffer_Read(&s->buf.dbl.ctrl, out);
		can_irq_restore(primask);
		return ok ? ERR_NONE : ERR_NO_DATA;
	}

	/* 5：环形缓冲模式：弹出到达最早的一帧 */
	if (s->mode == CAN_RX_MODE_RING) {
		primask = can_irq_save();
		ok = RingBuffer_Pop(&s->buf.ring.ctrl, out);
		can_irq_restore(primask);
		return ok ? ERR_NONE : ERR_NO_DATA;
	}

	/* 6：未知缓冲模式 */
	return ERR_STATE;
}

/*!
 * @brief 解除旧句柄、清空槽位表，按 HAL 状态启动或复用总线后绑定句柄。
 */
error_code_m Can_Init(Can_t *self, hal_fdcan_handle_t *hfdcan) {
	hal_fdcan_state_t state;
	uint8_t i;

	/* 1：检查输入参数 */
	if ((self == NULL) || (hfdcan == NULL)) {
		return ERR_PARAM;
	}

	/* 2：先清空句柄与所有槽位，保证失败时对象处于未绑定状态 */
	self->hfdcan = NULL;
	for (i = 0U; i < CAN_RX_SLOT_MAX; i++) {
		self->rx[i].used = 0U;
	}

	/* 3：总线已处于 ACTIVE 则直接复用；处于 IDLE 则启动；其它状态拒绝初始化 */
	state = HAL_FDCAN_GetState(hfdcan);
	if (state == HAL_FDCAN_STATE_ACTIVE) {
		self->hfdcan = hfdcan;
		return ERR_NONE;
	}
	if (state != HAL_FDCAN_STATE_IDLE) {
		return ERR_STATE;
	}
	if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
		return ERR_FAIL;
	}

	/* 4：绑定句柄 */
	self->hfdcan = hfdcan;
	return ERR_NONE;
}

/*!
 * @brief 校验过滤参数后在临界区内扫描槽位表，登记过滤条件并按模式初始化缓冲区。
 */
error_code_m Can_Subscribe(Can_t *self, uint32_t id, uint32_t mask, uint8_t ext_mode,
                           uint8_t len_filter, CanRxMode_m mode, uint8_t *slot_out) {
	uint8_t i;
	uint32_t primask;

	/* 1：检查实例、输出指针以及 ext_mode / len_filter / mode 的取值范围 */
	if ((self == NULL) || (slot_out == NULL)) {
		return ERR_PARAM;
	}
	if ((ext_mode > CAN_EXT_MODE_ANY) ||
	    ((len_filter > CAN_DATA_MAX) && (len_filter != CAN_RX_LEN_ANY)) ||
	    ((mode != CAN_RX_MODE_DOUBLE) && (mode != CAN_RX_MODE_RING) &&
	     (mode != CAN_RX_MODE_SINGLE))) {
		return ERR_PARAM;
	}
	if (self->hfdcan == NULL) {
		return ERR_STATE;
	}

	/* 2：关中断进入临界区，逐个扫描槽位表 */
	primask = can_irq_save();
	for (i = 0U; i < CAN_RX_SLOT_MAX; i++) {
		CanRxSlot_t *s = &self->rx[i];

		if (s->used != 0U) {
			continue;
		}

		/* 3：找到空槽：登记过滤条件与缓冲模式，并按模式复位缓冲区 */
		s->id = id;
		s->mask = mask;
		s->ext_mode = ext_mode;
		s->len_filter = len_filter;
		s->mode = mode;
		if (mode == CAN_RX_MODE_SINGLE) {
			s->buf.single.fresh = false;
		} else if (mode == CAN_RX_MODE_DOUBLE) {
			DoubleBuffer_Init(&s->buf.dbl.ctrl, s->buf.dbl.frame, (uint16_t)sizeof(CanFrame_t));
		} else {
			RingBuffer_Init(&s->buf.ring.ctrl, s->buf.ring.frame, (uint16_t)sizeof(CanFrame_t),
			                (uint16_t)CAN_RX_RING_DEPTH);
		}
		s->used = 1U;

		/* 4：标记已分配后退出临界区，再把槽位号交还调用方 */
		can_irq_restore(primask);
		*slot_out = i;
		return ERR_NONE;
	}
	/* 5：没有空槽：退出临界区并报告状态错误 */
	can_irq_restore(primask);

	return ERR_STATE;
}

/*!
 * @brief 中断侧把一帧数据规范化为 CanFrame_t，在临界区内按过滤条件分发到各槽位缓冲区。
 */
void Can_Push_Rx_Frame(Can_t *self, uint32_t id, uint8_t extended, const uint8_t *data,
                       uint8_t len) {
	CanFrame_t frame;
	uint8_t i;
	uint32_t primask;

	/* 1：检查输入，非法帧直接丢弃 */
	if ((self == NULL) || (len > CAN_DATA_MAX) || (extended > 1U) ||
	    ((len > 0U) && (data == NULL))) {
		return;
	}

	/* 2：组统一帧：先整体清零，再填 ID、格式、长度与数据域 */
	memset(&frame, 0, sizeof(frame));
	frame.id = id;
	frame.extended = extended;
	frame.len = len;
	if (len > 0U) {
		memcpy(frame.data, data, len);
	}

	/* 3：关中断进入临界区，遍历所有槽位 */
	primask = can_irq_save();
	for (i = 0U; i < CAN_RX_SLOT_MAX; i++) {
		CanRxSlot_t *s = &self->rx[i];

		if (s->used == 0U) {
			continue;
		}

		/* 4：ID 掩码、帧格式、数据长度三级过滤，任一不匹配则跳过该槽位 */
		if (((frame.id ^ s->id) & s->mask) != 0U) {
			continue;
		}
		if ((s->ext_mode != CAN_EXT_MODE_ANY) && (s->ext_mode != frame.extended)) {
			continue;
		}
		if ((s->len_filter != CAN_RX_LEN_ANY) && (s->len_filter != frame.len)) {
			continue;
		}

		/* 5：按槽位模式写入：双缓冲覆盖写槽并置新帧标志，环形缓冲满时丢弃新帧，
         *    单缓冲覆盖最新帧并置 fresh */
		if (s->mode == CAN_RX_MODE_DOUBLE) {
			DoubleBuffer_Push(&s->buf.dbl.ctrl, &frame);
		} else if (s->mode == CAN_RX_MODE_RING) {
			(void)RingBuffer_Push(&s->buf.ring.ctrl, &frame);
		} else if (s->mode == CAN_RX_MODE_SINGLE) {
			s->buf.single.frame = frame;
			s->buf.single.fresh = true;
		}
	}
	/* 6：退出临界区 */
	can_irq_restore(primask);
}
