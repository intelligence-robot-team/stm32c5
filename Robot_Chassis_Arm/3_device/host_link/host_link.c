/*!
 * @file    host_link.c
 * @brief   上位机通信链路设备抽象基类实现：统一接口判空并转发到 Ops 表。
 */

#include "host_link.h"
#include <stddef.h>

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 清空 ops，使基类在子类绑定前不可用。
 */
error_code_m HostLink_Init(struct HostLink *self) {
	/* 1：判空 */
	if (self == NULL) {
		return ERR_PARAM;
	}

	/* 2：清空接口表 */
	self->ops = NULL;
	return ERR_NONE;
}

/*!
 * @brief 判空并检查 ops 已绑定时，转发到子类的读实现。
 */
error_code_m HostLink_Read(struct HostLink *self, CanFrame_t *frame) {
	/* 1：检查参数 */
	if ((self == NULL) || (frame == NULL)) {
		return ERR_PARAM;
	}

	/* 2：接口表未绑定或读函数为空时视为状态未就绪 */
	if ((self->ops == NULL) || (self->ops->Read == NULL)) {
		return ERR_STATE;
	}

	/* 3：转发到子类实现 */
	return self->ops->Read(self, frame);
}

/*!
 * @brief 判空并检查 ops 已绑定时，转发到子类的写实现。
 */
error_code_m HostLink_Write(struct HostLink *self, const CanFrame_t *frame) {
	/* 1：检查参数 */
	if ((self == NULL) || (frame == NULL)) {
		return ERR_PARAM;
	}

	/* 2：接口表未绑定或写函数为空时视为状态未就绪 */
	if ((self->ops == NULL) || (self->ops->Write == NULL)) {
		return ERR_STATE;
	}

	/* 3：转发到子类实现 */
	return self->ops->Write(self, frame);
}
