/*!
 * @file    mecanum_types.h
 * @brief   麦轮相关跨文件共享类型：轮序、几何参数、车体速度、位姿。
 *
 * 放在 5_common/type/ 供通用算法（5_common/algorithm）与底盘服务（2_service）共同使用；
 * 本文件只定义类型，不包含任何算法或项目参数。
 */

#ifndef MECANUM_TYPES_H
#define MECANUM_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#define MECANUM_WHEEL_NUM (4U) /*!< 麦轮底盘轮数 */

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 麦轮轮序（数组下标固定）：0=左前 FL，1=左后 RL，2=右前 FR，3=右后 RR。
 */
typedef enum {
	MECANUM_WHEEL_FL = 0, /*!< 左前 */
	MECANUM_WHEEL_RL = 1, /*!< 左后 */
	MECANUM_WHEEL_FR = 2, /*!< 右前 */
	MECANUM_WHEEL_RR = 3  /*!< 右后 */
} MecanumWheel_m;

/*!
 * @brief 麦轮几何参数：具体数值由服务/项目配置提供，不在通用类型里写死。
 */
typedef struct {
	float wheel_diameter_mm; /*!< 轮径 D，mm */
	float half_wheelbase_mm; /*!< 半轴距 L，mm */
	float half_track_mm;     /*!< 半轮距 W，mm */
} MecanumGeometry_t;

/*!
 * @brief 车体速度：+x 前、+y 左、wz 逆时针为正。
 */
typedef struct {
	float vx_mm_s;  /*!< 前向速度，mm/s */
	float vy_mm_s;  /*!< 左向速度，mm/s */
	float wz_rad_s; /*!< 逆时针角速度，rad/s */
} MecanumVelocity_t;

/*!
 * @brief 里程计位姿（场地系）。
 */
typedef struct {
	float x_mm;    /*!< 场地系 x，mm */
	float y_mm;    /*!< 场地系 y，mm */
	float yaw_deg; /*!< 航向角，deg，[-180, 180] */
} MecanumPose_t;

#ifdef __cplusplus
}
#endif

#endif /* MECANUM_TYPES_H */
