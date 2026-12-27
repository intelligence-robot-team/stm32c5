/*!
 * @file    motor.h
 * @brief   电机设备抽象基类：统一电机轴速度、位置与增量接口。
 *
 * 本文件定义电机基类 Motor_t、运行期多态接口表 MotorOps_t 以及对外统一接口。
 * 上层只依赖 Motor_t，不包含具体协议子类；子类在自己的 Init 中绑定 Ops 表。
 *
 * 单位约定（所有子类对外一致）：
 *   - 速度：RPM（电机轴转/分）
 *   - 位置：rev（电机轴连续累计转数，带符号）
 *   - 增量：rev（本次新帧相对上次新帧的增量）
 * 协议内部的 0.1 RPM、65536 count/rev、3600 count/rev 等换算全部封装在子类内部。
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
typedef struct Motor Motor_t;

/*!
 * @brief 电机子类的运行期多态接口表。
 */
typedef struct {
	/*! @brief 设置电机轴目标转速，单位 RPM。 */
	error_code_m (*Set_Speed)(Motor_t *self, float speed_rpm);

	/*! @brief 发起一次位置查询，不等待应答。 */
	error_code_m (*Request_Position)(Motor_t *self);

	/*! @brief 读取连续累计的电机轴位置，单位 rev。 */
	error_code_m (*Read_Position)(Motor_t *self, float *position_rev);

	/*! @brief 读取本次新帧相对上次新帧的增量，单位 rev。 */
	error_code_m (*Read_Delta)(Motor_t *self, float *delta_rev);
} MotorOps_t;

/*!
 * @brief 电机抽象基类对象，保存接口表与所有子类共有的位置状态。
 */
struct Motor {
	const MotorOps_t *ops;  /*!< 唯一接口表，由具体子类 Init 绑定。 */
	float position_rev;     /*!< 连续累计电机轴转数，单位 rev。 */
	bool position_valid;    /*!< 是否已收到过有效位置帧。 */
	float delta_rev;        /*!< 最近一次新帧相对上次新帧的增量，单位 rev。 */
	int64_t total_counts;   /*!< 连续累计计数值，由具体子类维护。 */
	uint32_t last_raw_code; /*!< 上次驱动器原始计数（模 2^32 补码编码）。 */
	bool have_raw;          /*!< 是否已有 last_raw_code 基线。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化电机基类状态并清空 Ops 表。
 * @param self 电机基类对象。
 * @return ERR_NONE 成功；ERR_PARAM self 为空。
 */
error_code_m Motor_Init(Motor_t *self);

/*!
 * @brief 设置电机轴目标转速。
 * @param self 电机基类对象。
 * @param speed_rpm 目标转速，单位 RPM。
 * @return 成功返回子类实现的结果；self 为空返回 ERR_PARAM；Ops 未绑定时返回 ERR_STATE。
 */
error_code_m Motor_Set_Speed(Motor_t *self, float speed_rpm);

/*!
 * @brief 发送一次位置查询，不等待应答。
 * @param self 电机基类对象。
 * @return 成功返回子类实现的结果；self 为空返回 ERR_PARAM；Ops 未绑定时返回 ERR_STATE。
 */
error_code_m Motor_Request_Position(Motor_t *self);

/*!
 * @brief 读取连续累计的电机轴位置。
 * @param self 电机基类对象。
 * @param position_rev 输出位置，单位 rev。
 * @return 成功返回 ERR_NONE；参数非法返回 ERR_PARAM；Ops 未绑定返回 ERR_STATE；
 *         从未收到有效位置返回 ERR_NO_DATA；其余错误码由子类返回。
 */
error_code_m Motor_Read_Encoder_Position(Motor_t *self, float *position_rev);

/*!
 * @brief 读取最近一次新帧相对上次新帧的增量。
 * @param self 电机基类对象。
 * @param delta_rev 输出增量，单位 rev；无新帧时输出 0。
 * @return 成功返回 ERR_NONE；参数非法返回 ERR_PARAM；Ops 未绑定返回 ERR_STATE；
 *         从未收到有效位置返回 ERR_NO_DATA；其余错误码由子类返回。
 */
error_code_m Motor_Read_Encoder_Delta(Motor_t *self, float *delta_rev);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
