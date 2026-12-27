/*!
 * @file    mecanum_kinematics.c
 * @brief   通用四轮麦轮运动学实现：逆解、正解、轮缘线速度→RPM。
 *
 * 轮序、坐标与单位约定见 mecanum_kinematics.h；本文件不依赖任何硬件。
 */

#include "mecanum_kinematics.h"
#include <math.h>

/*================================================= 宏定义 =================================================*/
#define MECANUM_PI (3.14159265358979323846f) /*!< 圆周率 */
#define MECANUM_SECONDS_PER_MINUTE (60.0f)   /*!< 每分钟秒数，mm/s → mm/min 用 */
#define MECANUM_SUM_SCALE (0.25f)            /*!< 四轮求和后的 1/4 平均系数 */
#define MECANUM_WHEEL_COUNT_F (4.0f)         /*!< 轮数（浮点），正解角速度分母用 */

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验几何参数：轮径为正，半轴距/半轮距非负且二者之和为正。
 */
error_code_m MecanumKinematics_Check_Geometry(const MecanumGeometry_t *geometry) {
	/* 1：检查输入指针 */
	if (geometry == NULL) {
		return ERR_PARAM;
	}

	/* 2：轮径必须为正，否则无法换算转速 */
	if (!(geometry->wheel_diameter_mm > 0.0f)) {
		return ERR_PARAM;
	}

	/* 3：半轴距、半轮距允许为 0，但不能为负 */
	if (!(geometry->half_wheelbase_mm >= 0.0f) || !(geometry->half_track_mm >= 0.0f)) {
		return ERR_PARAM;
	}

	/* 4：二者之和必须为正，否则旋转项无意义 */
	if (!((geometry->half_wheelbase_mm + geometry->half_track_mm) > 0.0f)) {
		return ERR_PARAM;
	}
	return ERR_NONE;
}

/*!
 * @brief 按 X 型布局把车体速度分解为四个轮子的接地线速度。
 */
error_code_m MecanumKinematics_Inverse(const MecanumGeometry_t *geometry,
                                       const MecanumVelocity_t *velocity,
                                       float wheel_linear_mm_s[MECANUM_WHEEL_NUM]) {
	float k;
	float rot;

	/* 1：检查输入指针 */
	if ((velocity == NULL) || (wheel_linear_mm_s == NULL)) {
		return ERR_PARAM;
	}

	/* 2：校验几何参数 */
	if (MecanumKinematics_Check_Geometry(geometry) != ERR_NONE) {
		return ERR_PARAM;
	}

	/* 3：旋转系数 k = L + W，rot 为旋转贡献的各轮线速度 */
	k = geometry->half_wheelbase_mm + geometry->half_track_mm;
	rot = k * velocity->wz_rad_s;

	/* 4：FL/RL/FR/RR 四轮分别加减 vy 与 rot */
	wheel_linear_mm_s[MECANUM_WHEEL_FL] = velocity->vx_mm_s - velocity->vy_mm_s - rot;
	wheel_linear_mm_s[MECANUM_WHEEL_RL] = velocity->vx_mm_s + velocity->vy_mm_s - rot;
	wheel_linear_mm_s[MECANUM_WHEEL_FR] = velocity->vx_mm_s + velocity->vy_mm_s + rot;
	wheel_linear_mm_s[MECANUM_WHEEL_RR] = velocity->vx_mm_s - velocity->vy_mm_s + rot;
	return ERR_NONE;
}

/*!
 * @brief 由四轮线速度反推车体的 vx、vy、wz。
 */
error_code_m MecanumKinematics_Forward(const MecanumGeometry_t *geometry,
                                       const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                       MecanumVelocity_t *velocity) {
	float k;

	/* 1：检查输入指针 */
	if ((wheel_linear_mm_s == NULL) || (velocity == NULL)) {
		return ERR_PARAM;
	}

	/* 2：校验几何参数 */
	if (MecanumKinematics_Check_Geometry(geometry) != ERR_NONE) {
		return ERR_PARAM;
	}

	k = geometry->half_wheelbase_mm + geometry->half_track_mm;

	/* 3：vx 为四轮线速度的平均值 */
	velocity->vx_mm_s =
	    (wheel_linear_mm_s[MECANUM_WHEEL_FL] + wheel_linear_mm_s[MECANUM_WHEEL_RL] +
	     wheel_linear_mm_s[MECANUM_WHEEL_FR] + wheel_linear_mm_s[MECANUM_WHEEL_RR]) *
	    MECANUM_SUM_SCALE;

	/* 4：vy 为左侧轮取反、右侧轮保持后的平均值 */
	velocity->vy_mm_s =
	    (-wheel_linear_mm_s[MECANUM_WHEEL_FL] + wheel_linear_mm_s[MECANUM_WHEEL_RL] +
	     wheel_linear_mm_s[MECANUM_WHEEL_FR] - wheel_linear_mm_s[MECANUM_WHEEL_RR]) *
	    MECANUM_SUM_SCALE;

	/* 5：wz 为右侧两轮与左侧两轮之差除以 4k */
	velocity->wz_rad_s =
	    ((wheel_linear_mm_s[MECANUM_WHEEL_FR] + wheel_linear_mm_s[MECANUM_WHEEL_RR]) -
	     (wheel_linear_mm_s[MECANUM_WHEEL_FL] + wheel_linear_mm_s[MECANUM_WHEEL_RL])) /
	    (MECANUM_WHEEL_COUNT_F * k);
	return ERR_NONE;
}

/*!
 * @brief 用 60 / (π·D) 把各轮线速度（mm/s）换算为轮轴转速（RPM）。
 */
error_code_m MecanumKinematics_Linear_To_Rpm(const MecanumGeometry_t *geometry,
                                             const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                             float wheel_rpm[MECANUM_WHEEL_NUM]) {
	float factor;
	uint8_t i;

	/* 1：检查输入指针 */
	if ((wheel_linear_mm_s == NULL) || (wheel_rpm == NULL)) {
		return ERR_PARAM;
	}

	/* 2：校验几何参数 */
	if (MecanumKinematics_Check_Geometry(geometry) != ERR_NONE) {
		return ERR_PARAM;
	}

	/* 3：mm/s → mm/min → 转速：每分钟秒数 / (π × 轮径) */
	factor = MECANUM_SECONDS_PER_MINUTE / (MECANUM_PI * geometry->wheel_diameter_mm);

	/* 4：逐轮换算 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		wheel_rpm[i] = wheel_linear_mm_s[i] * factor;
	}
	return ERR_NONE;
}
