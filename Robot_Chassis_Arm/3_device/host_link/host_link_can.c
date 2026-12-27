/*!
 * @file    host_link_can.c
 * @brief   CAN 上位机链路子类实现：把 HostLink 读写转发到绑定的 Can 与槽位。
 */

#include "host_link_can.h"
#include <stddef.h>
#include "container_of.h"

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 从基类指针回取子类对象，并转发到 Can_Read。
 */
static error_code_m host_link_can_read(struct HostLink *link, CanFrame_t *frame) {
	HostLinkCAN_t *self = container_of(link, HostLinkCAN_t, base);

	return Can_Read(self->can, self->slot, frame);
}

/*!
 * @brief 从基类指针回取子类对象，并转发到 Can_Write。
 */
static error_code_m host_link_can_write(struct HostLink *link, const CanFrame_t *frame) {
	HostLinkCAN_t *self = container_of(link, HostLinkCAN_t, base);

	return Can_Write(self->can, frame);
}

/*================================================= 内部静态变量 =================================================*/
static const HostLinkOps_t s_host_link_can_ops = {
    .Read = host_link_can_read,  /*!< 读实现。 */
    .Write = host_link_can_write /*!< 写实现。 */
}; /*!< CAN 链路的接口表。 */

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验参数与槽位状态后，绑定 Can、槽位与接口表。
 */
error_code_m HostLink_CAN_Init(HostLinkCAN_t *self, Can_t *can, uint8_t slot) {
	error_code_m ret;

	/* 1：检查参数与槽位范围 */
	if ((self == NULL) || (can == NULL) || (slot >= CAN_RX_SLOT_MAX)) {
		return ERR_PARAM;
	}

	/* 2：先清空基类接口表 */
	ret = HostLink_Init(&self->base);
	if (ret != ERR_NONE) {
		return ret;
	}

	/* 3：保存 Can 与槽位；槽位尚未 Can_Subscribe 时保持 ops 为空 */
	self->can = can;
	self->slot = slot;
	if (!can->rx[slot].used) {
		return ERR_STATE;
	}

	/* 4：绑定接口表 */
	self->base.ops = &s_host_link_can_ops;
	return ERR_NONE;
}
