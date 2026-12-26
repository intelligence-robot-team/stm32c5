/*!
 * @file    chassis_control.c
 * @brief   底盘控制模块实现：绑定电机抽象接口，车体速度经麦轮逆解后写入电机转速。
 *
 * 两条下发路径：
 *   - 车体速度：麦轮逆解 → 轮线速度 → 电机 RPM → 逐轮方向符号 → 限幅 → Motor_Set_Speed；
 *   - 四轮直控：跳过逆解与方向符号，只做电机 RPM 限幅后下发。
 */

#include "chassis_control.h"
#include "chassis_config.h"
#include "mecanum_kinematics.h"
#include "math_utils.h"
#include <stddef.h>

/*================================================= 内部静态变量 =================================================*/
/*! @brief 麦轮几何参数，数值取自 chassis_config.h 的编译期配置。 */
static const MecanumGeometry_t s_geometry = {
    .wheel_diameter_mm = CHASSIS_WHEEL_DIAMETER_MM,
    .half_wheelbase_mm = CHASSIS_HALF_WHEELBASE_MM,
    .half_track_mm = CHASSIS_HALF_TRACK_MM,
};

/*! @brief 逐轮方向符号，下标顺序 L0/L1/R0/R1 对齐 FL/RL/FR/RR。 */
static const float s_wheel_dir_sign[MECANUM_WHEEL_NUM] = {
    CHASSIS_WHEEL_DIR_SIGN_L0,
    CHASSIS_WHEEL_DIR_SIGN_L1,
    CHASSIS_WHEEL_DIR_SIGN_R0,
    CHASSIS_WHEEL_DIR_SIGN_R1,
};

static Motor_t *s_motors[MECANUM_WHEEL_NUM]; /*!< 已绑定的四个电机抽象接口，顺序 L0/L1/R0/R1。 */
static bool s_initialized; /*!< 是否已完成 Init 且几何/方向符号检查通过。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 检查四个逐轮方向符号是否都只取 +1 或 -1。
 */
static bool chassis_control_dir_sign_valid(void) {
	uint8_t i;

	/* 1：逐轮检查方向符号只能为 +1（同向）或 -1（反装） */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		if ((s_wheel_dir_sign[i] != 1.0f) && (s_wheel_dir_sign[i] != -1.0f)) {
			return false;
		}
	}
	return true;
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 检查电机数组、麦轮几何与方向符号后绑定四个电机。
 */
error_code_m ChassisControl_Init(Motor_t *const motors[MECANUM_WHEEL_NUM]) {
	uint8_t i;

	/* 1：检查数组指针与四个电机元素均非空 */
	if (motors == NULL) {
		return ERR_PARAM;
	}
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		if (motors[i] == NULL) {
			return ERR_PARAM;
		}
	}

	/* 2：检查麦轮几何参数与逐轮方向符号，非法则保持未初始化 */
	if ((MecanumKinematics_Check_Geometry(&s_geometry) != ERR_NONE) ||
	    !chassis_control_dir_sign_valid()) {
		s_initialized = false;
		return ERR_PARAM;
	}

	/* 3：保存电机接口并标记初始化完成 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		s_motors[i] = motors[i];
	}
	s_initialized = true;
	return ERR_NONE;
}

/*!
 * @brief 车体速度经麦轮逆解、轮径换算与方向符号后，限幅下发给四个电机。
 */
error_code_m ChassisControl_Set_Body_Velocity(const MecanumVelocity_t *velocity) {
	error_code_m err;
	error_code_m ret = ERR_NONE;
	float wheel_linear[MECANUM_WHEEL_NUM];
	float wheel_rpm[MECANUM_WHEEL_NUM];
	uint8_t i;

	/* 1：检查输入指针与初始化状态 */
	if (velocity == NULL) {
		return ERR_PARAM;
	}
	if (!s_initialized) {
		return ERR_STATE;
	}

	/* 2：麦轮逆解得到各轮线速度，再按轮径换算为电机 RPM */
	err = MecanumKinematics_Inverse(&s_geometry, velocity, wheel_linear);
	if (err != ERR_NONE) {
		return err;
	}
	err = MecanumKinematics_Linear_To_Rpm(&s_geometry, wheel_linear, wheel_rpm);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：逐轮方向符号：电机方向反装的轮子在这里翻转目标转速，并按电机 RPM 上限限幅 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		wheel_rpm[i] = Math_Clamp(wheel_rpm[i] * s_wheel_dir_sign[i], -CHASSIS_MAX_MOTOR_RPM,
		                          CHASSIS_MAX_MOTOR_RPM);
	}

	/* 4：四个电机都尝试下发，避免某个失败导致其余保持旧速度；记录第一个错误码 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		err = Motor_Set_Speed(s_motors[i], wheel_rpm[i]);
		if ((err != ERR_NONE) && (ret == ERR_NONE)) {
			ret = err;
		}
	}
	return ret;
}

/*!
 * @brief 四轮直控：电机轴 RPM 只做限幅后直接下发，跳过逆解与方向符号。
 */
error_code_m ChassisControl_Set_Wheel_Speed(const float motor_rpm[MECANUM_WHEEL_NUM]) {
	error_code_m err;
	error_code_m ret = ERR_NONE;
	uint8_t i;

	/* 1：检查输入指针与初始化状态 */
	if (motor_rpm == NULL) {
		return ERR_PARAM;
	}
	if (!s_initialized) {
		return ERR_STATE;
	}

	/* 2：逐轮按电机 RPM 上限限幅后下发，记录第一个错误码 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		err = Motor_Set_Speed(
		    s_motors[i], Math_Clamp(motor_rpm[i], -CHASSIS_MAX_MOTOR_RPM, CHASSIS_MAX_MOTOR_RPM));
		if ((err != ERR_NONE) && (ret == ERR_NONE)) {
			ret = err;
		}
	}
	return ret;
}
