/*!
 * @file    motor.c
 * @brief   电机设备抽象基类实现：公共状态初始化与 Ops 判空转发。
 */

#include "motor.h"
#include <stddef.h>

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 清空电机基类的接口表与位置状态。
 */
error_code_m Motor_Init(Motor_t *self) {
	/* 1：检查输入指针，避免解引用空指针 */
	if (self == NULL) {
		return ERR_PARAM;
	}

	/* 2：恢复默认状态，等待具体子类绑定 Ops 表 */
	self->ops = NULL;
	self->position_rev = 0.0f;
	self->position_valid = false;
	self->delta_rev = 0.0f;
	self->total_counts = 0;
	self->last_raw_code = 0U;
	self->have_raw = false;
	return ERR_NONE;
}

/*!
 * @brief 检查 Ops 后把设置速度请求转发给具体子类。
 */
error_code_m Motor_Set_Speed(Motor_t *self, float speed_rpm) {
	/* 1：检查实例与 Ops 指针 */
	if (self == NULL) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Set_Speed == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给具体子类，错误码原样返回 */
	return self->ops->Set_Speed(self, speed_rpm);
}

/*!
 * @brief 检查 Ops 后把位置查询请求转发给具体子类。
 */
error_code_m Motor_Request_Position(Motor_t *self) {
	/* 1：检查实例与 Ops 指针 */
	if (self == NULL) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Request_Position == NULL)) {
		return ERR_STATE;
	}

	/* 2：只发出查询，不等待应答 */
	return self->ops->Request_Position(self);
}

/*!
 * @brief 检查参数与 Ops 后读取子类的连续累计位置。
 */
error_code_m Motor_Read_Encoder_Position(Motor_t *self, float *position_rev) {
	/* 1：检查实例、输出指针与 Ops 绑定 */
	if ((self == NULL) || (position_rev == NULL)) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Read_Position == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给子类：有新帧则解析并更新连续位置，无新帧则沿用缓存 */
	return self->ops->Read_Position(self, position_rev);
}

/*!
 * @brief 检查参数与 Ops 后读取子类的位置增量。
 */
error_code_m Motor_Read_Encoder_Delta(Motor_t *self, float *delta_rev) {
	/* 1：检查实例、输出指针与 Ops 绑定 */
	if ((self == NULL) || (delta_rev == NULL)) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Read_Delta == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给子类：有新帧时输出相对上次新帧的增量，无新帧输出 0 */
	return self->ops->Read_Delta(self, delta_rev);
}
