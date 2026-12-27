/*!
 * @file    imu.h
 * @brief   IMU 设备抽象基类：统一三轴姿态角、角速度与加速度读取接口。
 *
 * 本文件定义 IMU 基类 Imu_t、运行期多态接口表 ImuOps_t 以及对外统一接口。
 * 上层只依赖 Imu_t，不包含具体型号子类；子类在自己的 Init 中绑定 Ops 表。
 * 角度单位统一为度，角速度单位统一为 deg/s，加速度单位统一为 g；
 * 置偏量保存在基类 offset_deg 中，由所有子类共用，仅作用于姿态角。
 */

#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "container_of.h"
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 三轴姿态角，单位度。
 */
typedef struct {
	float x_deg; /*!< roll。 */
	float y_deg; /*!< pitch。 */
	float z_deg; /*!< yaw，底盘航向使用。 */
} ImuAngle_t;

/*!
 * @brief 三轴角速度（陀螺仪测量值），单位 deg/s。
 */
typedef struct {
	float x_deg_s; /*!< x 轴角速度。 */
	float y_deg_s; /*!< y 轴角速度。 */
	float z_deg_s; /*!< z 轴角速度。 */
} ImuAngularVelocity_t;

/*!
 * @brief 三轴加速度（加速度计测量值，含重力分量），单位 g。
 */
typedef struct {
	float x_g; /*!< x 轴加速度。 */
	float y_g; /*!< y 轴加速度。 */
	float z_g; /*!< z 轴加速度。 */
} ImuAcceleration_t;

typedef struct Imu Imu_t;

/*!
 * @brief IMU 子类的运行期多态接口表。
 */
typedef struct {
	error_code_m (*Get_Angle)(Imu_t *self, ImuAngle_t *angle); /*!< 读取已叠加置偏的三轴姿态角。 */
	error_code_m (*Set_Angle)(Imu_t *self,
	                          const ImuAngle_t *angle); /*!< 把当前姿态角置为给定值（计算置偏）。 */
	error_code_m (*Get_Angular_Velocity)(
	    Imu_t *self, ImuAngularVelocity_t *angular_velocity); /*!< 读取未融合的三轴角速度。 */
	error_code_m (*Get_Acceleration)(
	    Imu_t *self, ImuAcceleration_t *acceleration); /*!< 读取未融合的三轴加速度。 */
} ImuOps_t;

/*!
 * @brief IMU 抽象基类对象，保存接口表与所有子类共有的置偏量。
 */
struct Imu {
	const ImuOps_t *ops;   /*!< 唯一接口表，由具体子类 Init 绑定。 */
	ImuAngle_t offset_deg; /*!< 三轴置偏量，读取时叠加、置角时更新。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化 IMU 基类：清空接口表与置偏量。
 * @param self IMU 基类对象。
 * @return ERR_NONE 成功；self 为空返回 ERR_PARAM。
 */
error_code_m Imu_Init(Imu_t *self);

/*!
 * @brief 读取已叠加置偏的三轴姿态角。
 * @param self IMU 基类对象。
 * @param angle 输出姿态角，单位度。
 * @return 成功返回子类实现的结果；self 或 angle 为空返回 ERR_PARAM；Ops 未绑定时返回 ERR_STATE；
 *         其余错误码由子类返回（如尚无有效数据返回 ERR_NO_DATA）。
 */
error_code_m Imu_Get_Angle(Imu_t *self, ImuAngle_t *angle);

/*!
 * @brief 把当前姿态角置为给定值，由子类据此计算并保存置偏量。
 * @param self IMU 基类对象。
 * @param angle 期望的当前姿态角，单位度。
 * @return 成功返回子类实现的结果；self 或 angle 为空返回 ERR_PARAM；Ops 未绑定时返回 ERR_STATE；
 *         其余错误码由子类返回（如尚无有效数据返回 ERR_NO_DATA）。
 */
error_code_m Imu_Set_Angle(Imu_t *self, const ImuAngle_t *angle);

/*!
 * @brief 读取未经姿态解算的三轴角速度（陀螺仪测量值）。
 * @param self IMU 基类对象。
 * @param angular_velocity 输出角速度，单位 deg/s。
 * @return 成功返回子类实现的结果；self 或 angular_velocity 为空返回 ERR_PARAM；
 *         Ops 未绑定时返回 ERR_STATE；尚无有效数据返回 ERR_NO_DATA。
 */
error_code_m Imu_Get_Angular_Velocity(Imu_t *self, ImuAngularVelocity_t *angular_velocity);

/*!
 * @brief 读取未经姿态解算的三轴加速度（加速度计测量值，含重力分量）。
 * @param self IMU 基类对象。
 * @param acceleration 输出加速度，单位 g。
 * @return 成功返回子类实现的结果；self 或 acceleration 为空返回 ERR_PARAM；
 *         Ops 未绑定时返回 ERR_STATE；尚无有效数据返回 ERR_NO_DATA。
 */
error_code_m Imu_Get_Acceleration(Imu_t *self, ImuAcceleration_t *acceleration);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
