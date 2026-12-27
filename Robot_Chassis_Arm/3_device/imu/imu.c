/*!
 * @file    imu.c
 * @brief   IMU 设备抽象基类实现：公共置偏状态初始化与 Ops 判空转发。
 */

#include "imu.h"

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 清空 IMU 基类的接口表与三轴置偏量。
 */
error_code_m Imu_Init(Imu_t *self) {
	/* 1：检查输入指针，避免解引用空指针 */
	if (self == NULL) {
		return ERR_PARAM;
	}

	/* 2：恢复默认状态，等待具体子类绑定 Ops 表 */
	self->ops = NULL;
	self->offset_deg.x_deg = 0.0f;
	self->offset_deg.y_deg = 0.0f;
	self->offset_deg.z_deg = 0.0f;
	return ERR_NONE;
}

/*!
 * @brief 检查 Ops 后把读取姿态角请求转发给具体子类。
 */
error_code_m Imu_Get_Angle(Imu_t *self, ImuAngle_t *angle) {
	/* 1：检查实例、输出指针与 Ops 绑定 */
	if ((self == NULL) || (angle == NULL)) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Get_Angle == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给子类读取已叠加置偏的姿态角，错误码原样返回 */
	return self->ops->Get_Angle(self, angle);
}

/*!
 * @brief 检查 Ops 后把置角请求转发给具体子类。
 */
error_code_m Imu_Set_Angle(Imu_t *self, const ImuAngle_t *angle) {
	/* 1：检查实例、输入指针与 Ops 绑定 */
	if ((self == NULL) || (angle == NULL)) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Set_Angle == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给子类计算置偏量，错误码原样返回 */
	return self->ops->Set_Angle(self, angle);
}

/*!
 * @brief 检查 Ops 后把读取角速度请求转发给具体子类。
 */
error_code_m Imu_Get_Angular_Velocity(Imu_t *self, ImuAngularVelocity_t *angular_velocity) {
	/* 1：检查实例、输出指针与 Ops 绑定 */
	if ((self == NULL) || (angular_velocity == NULL)) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Get_Angular_Velocity == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给子类读取未融合的角速度，错误码原样返回 */
	return self->ops->Get_Angular_Velocity(self, angular_velocity);
}

/*!
 * @brief 检查 Ops 后把读取加速度请求转发给具体子类。
 */
error_code_m Imu_Get_Acceleration(Imu_t *self, ImuAcceleration_t *acceleration) {
	/* 1：检查实例、输出指针与 Ops 绑定 */
	if ((self == NULL) || (acceleration == NULL)) {
		return ERR_PARAM;
	}
	if ((self->ops == NULL) || (self->ops->Get_Acceleration == NULL)) {
		return ERR_STATE;
	}

	/* 2：转发给子类读取未融合的加速度，错误码原样返回 */
	return self->ops->Get_Acceleration(self, acceleration);
}
