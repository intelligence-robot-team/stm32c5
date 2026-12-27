/*!
 * @file    mecanum_kinematics.h
 * @brief   通用四轮麦轮运动学（与具体项目无关）：逆解、正解、轮缘线速度→RPM。
 *
 * 约定：
 *   轮序（数组下标）：0=左前 FL，1=左后 RL，2=右前 FR，3=右后 RR（标准 X 型布局）
 *   坐标：+x 车体前方，+y 车体左方，绕 z 逆时针（右手系）为正
 *   单位：长度 mm，线速度 mm/s，角速度 rad/s，电机转速 RPM，角度 deg
 *   公式：k = L + W（L 半轴距，W 半轮距）
 *     u_FL = vx - vy - k*wz
 *     u_RL = vx + vy - k*wz
 *     u_FR = vx + vy + k*wz
 *     u_RR = vx - vy + k*wz
 * 共享类型（MecanumWheel_m / MecanumGeometry_t / MecanumVelocity_t / MecanumPose_t）
 * 定义在 5_common/type/mecanum_types.h。
 */

#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H

#include <stdint.h>
#include "error_code.h"
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 检查麦轮几何参数是否合法（D > 0，L >= 0，W >= 0，L + W > 0）。
 * @param geometry 麦轮几何参数。
 * @return 成功返回 ERR_NONE；geometry 为空或任一参数不满足约束返回 ERR_PARAM。
 */
error_code_m MecanumKinematics_Check_Geometry(const MecanumGeometry_t *geometry);

/*!
 * @brief 逆运动学：由车体速度解算各轮接地线速度。
 * @param geometry 麦轮几何参数。
 * @param velocity 车体速度（vx、vy 单位 mm/s，wz 单位 rad/s）。
 * @param wheel_linear_mm_s 输出各轮线速度，单位 mm/s，下标按 FL/RL/FR/RR 轮序。
 * @return 成功返回 ERR_NONE；指针为空或几何参数非法返回 ERR_PARAM。
 */
error_code_m MecanumKinematics_Inverse(const MecanumGeometry_t *geometry,
                                       const MecanumVelocity_t *velocity,
                                       float wheel_linear_mm_s[MECANUM_WHEEL_NUM]);

/*!
 * @brief 正运动学：由各轮接地线速度解算车体速度。
 *
 * 同一线性映射也可用于把“各轮位移增量 mm”换算成“车体系位移增量 mm”（此时忽略 wz）。
 * @param geometry 麦轮几何参数。
 * @param wheel_linear_mm_s 各轮线速度，单位 mm/s，下标按 FL/RL/FR/RR 轮序。
 * @param velocity 输出车体速度。
 * @return 成功返回 ERR_NONE；指针为空或几何参数非法返回 ERR_PARAM。
 */
error_code_m MecanumKinematics_Forward(const MecanumGeometry_t *geometry,
                                       const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                       MecanumVelocity_t *velocity);

/*!
 * @brief 轮缘线速度 → 轮轴转速。
 * @param geometry 麦轮几何参数，仅使用轮径 D。
 * @param wheel_linear_mm_s 各轮线速度，单位 mm/s。
 * @param wheel_rpm 输出各轮转速，单位 RPM。
 * @return 成功返回 ERR_NONE；指针为空或几何参数非法返回 ERR_PARAM。
 */
error_code_m MecanumKinematics_Linear_To_Rpm(const MecanumGeometry_t *geometry,
                                             const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                             float wheel_rpm[MECANUM_WHEEL_NUM]);

#ifdef __cplusplus
}
#endif

#endif /* MECANUM_KINEMATICS_H */
