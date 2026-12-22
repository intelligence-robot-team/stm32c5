/**
 ******************************************************************************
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
 * 共享类型（MecanumWheel_t / MecanumGeometry_t / MecanumVelocity_t / MecanumPose_t）
 * 定义在 5_common/type/mecanum_types.h。
 ******************************************************************************
 */

#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H

#include <stdint.h>
#include "error_code.h"
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 检查几何参数是否合法（D > 0，L >= 0，W >= 0，L + W > 0）。 */
error_code_t MecanumKinematics_CheckGeometry(const MecanumGeometry_t *geometry);

/* 逆运动学：车体速度 → 各轮接地线速度（mm/s，canonical 轮序 FL/RL/FR/RR）。 */
error_code_t MecanumKinematics_Inverse(const MecanumGeometry_t *geometry,
                                       const MecanumVelocity_t *velocity,
                                       float wheel_linear_mm_s[MECANUM_WHEEL_NUM]);

/* 正运动学：各轮接地线速度（mm/s） → 车体速度；
 * 同一线性映射也用于把“各轮位移增量 mm”换算成“车体系位移增量 mm”（此时忽略 wz）。 */
error_code_t MecanumKinematics_Forward(const MecanumGeometry_t *geometry,
                                       const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                       MecanumVelocity_t *velocity);

/* 轮缘线速度（mm/s） → 轮轴转速（RPM）。 */
error_code_t MecanumKinematics_LinearToRpm(const MecanumGeometry_t *geometry,
                                           const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                           float wheel_rpm[MECANUM_WHEEL_NUM]);

#ifdef __cplusplus
}
#endif

#endif /* MECANUM_KINEMATICS_H */
