/*!
 * @file    chassis_odometry.c
 * @brief   底盘里程计模块实现：电机增量 + IMU 航向积分世界系位姿。
 *
 * 采样流程：Request_Next 向四个电机发起位置查询 → 下一拍 Get_Pose 首次调用时读取四轮 rev 增量
 * 与 IMU 航向 → 轮增量换算为位移，按“上一拍航向与当前航向”的中点航向旋转到世界系后累加；
 * 同一采样周期内后续 Get_Pose 只返回缓存结果。世界航向零点由 IMU 的 Imu_Set_Angle() 管理，
 * 本模块不维护第二份 yaw 偏移。
 */

#include "chassis_odometry.h"
#include "chassis_config.h"
#include "mecanum_kinematics.h"
#include "math_utils.h"
#include <math.h>

/*================================================= 宏定义 =================================================*/
#define CHASSIS_PI (3.14159265358979323846f)  /*!< 圆周率。 */
#define CHASSIS_DEG2RAD (CHASSIS_PI / 180.0f) /*!< 角度（deg）转弧度（rad）的系数。 */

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

/*! @brief 底盘里程计运行状态。 */
typedef struct {
	Motor_t *motors[MECANUM_WHEEL_NUM]; /*!< 四个电机抽象接口，顺序 L0/L1/R0/R1。 */
	Imu_t *imu;                         /*!< IMU 抽象接口，航向取 z_deg。 */
	MecanumPose_t pose;                 /*!< 世界系位姿：x/y mm，yaw deg。 */
	float pending_delta_rev[MECANUM_WHEEL_NUM]; /*!< 已读取但尚未成功积分的轮增量，rev。 */
	bool need_delta_baseline;           /*!< Set_World_Pose 后丢弃下一拍轮子增量。 */
	bool sample_pending; /*!< Request_Next 后，下一次 Get_Pose 允许刷新一次。 */
	error_code_m last_update_err; /*!< 最近一次 Get_Pose 刷新时的读取结果。 */
	bool initialized;             /*!< 是否已完成 Init。 */
} ChassisOdometry_t;

static ChassisOdometry_t s_odom; /*!< 里程计模块唯一的运行状态实例。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 检查四个逐轮方向符号是否都只取 +1 或 -1。
 */
static bool chassis_odometry_dir_sign_valid(void) {
	uint8_t i;

	/* 1：逐轮检查方向符号只能为 +1（同向）或 -1（反装） */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		if ((s_wheel_dir_sign[i] != 1.0f) && (s_wheel_dir_sign[i] != -1.0f)) {
			return false;
		}
	}
	return true;
}

/*!
 * @brief 读取四轮增量与 IMU 航向，把它们积分成世界系位姿。
 */
static error_code_m chassis_odometry_update_readings(void) {
	error_code_m first_err = ERR_NONE;
	error_code_m err;
	float motor_delta_rev;
	ImuAngle_t imu_angle;
	uint8_t i;

	/* 1：检查初始化状态 */
	if (!s_odom.initialized) {
		return ERR_STATE;
	}

	/* 2：读四个电机本周期相对上次的位置增量（电机内部已做模 2^32 差分与 int64 累计），
	 *    成功读到的增量先累积到 pending，避免后续 IMU/其他轮读取失败时丢拍；
	 *    再读 IMU 三轴角度；记录第一个错误码 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		err = Motor_Read_Encoder_Delta(s_odom.motors[i], &motor_delta_rev);
		if (err == ERR_NONE) {
			s_odom.pending_delta_rev[i] += motor_delta_rev;
		} else if (first_err == ERR_NONE) {
			first_err = err;
		}
	}
	if (first_err == ERR_NONE) {
		err = Imu_Get_Angle(s_odom.imu, &imu_angle);
		if (err != ERR_NONE) {
			first_err = err;
		}
	}

	if (first_err != ERR_NONE) {
		return first_err;
	}

	/* 3：首次成功（Init 或 Set_World_Pose 之后）：世界航向直接取 IMU 输出；
	 *    本周期电机增量被消费但不计入位姿（作为新起点） */
	if (s_odom.need_delta_baseline) {
		for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
			s_odom.pending_delta_rev[i] = 0.0f;
		}
		s_odom.pose.yaw_deg = imu_angle.z_deg;
		s_odom.need_delta_baseline = false;
		return ERR_NONE;
	}

	/* 4：当前世界系航向直接取 IMU 的 z 轴（IMU 已负责零点与 wrap）；
	 *    仅用最短角差求旋转积分的中点航向 */
	float world_yaw_deg = imu_angle.z_deg;
	float dyaw_deg = Math_Wrap_Deg180(world_yaw_deg - s_odom.pose.yaw_deg);
	float yaw_mid_rad = (s_odom.pose.yaw_deg + 0.5f * dyaw_deg) * CHASSIS_DEG2RAD;

	/* 5：电机增量 rev → 各轮位移增量 mm（乘方向符号）→ 车体系位移增量 dvx/dvy */
	float mm_per_rev = CHASSIS_PI * s_geometry.wheel_diameter_mm;
	float wheel_delta_mm[MECANUM_WHEEL_NUM];
	MecanumVelocity_t body_delta; /* 这里复用同一线性映射：vx/vy 字段是位移 mm，wz 不用 */

	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		wheel_delta_mm[i] = s_odom.pending_delta_rev[i] * s_wheel_dir_sign[i] * mm_per_rev;
	}

	err = MecanumKinematics_Forward(&s_geometry, wheel_delta_mm, &body_delta);
	if (err != ERR_NONE) {
		return err;
	}

	/* 6：把车体系位移按中点航向旋转到世界系，并把世界系航向更新为 IMU 当前航向 */
	{
		float c = cosf(yaw_mid_rad);
		float s = sinf(yaw_mid_rad);

		s_odom.pose.x_mm += body_delta.vx_mm_s * c - body_delta.vy_mm_s * s;
		s_odom.pose.y_mm += body_delta.vx_mm_s * s + body_delta.vy_mm_s * c;
		s_odom.pose.yaw_deg = world_yaw_deg;
		for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
			s_odom.pending_delta_rev[i] = 0.0f;
		}
	}
	return ERR_NONE;
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 检查电机数组、IMU、几何与方向符号后绑定接口并复位位姿。
 */
error_code_m ChassisOdometry_Init(Motor_t *const motors[MECANUM_WHEEL_NUM], Imu_t *imu) {
	uint8_t i;

	/* 1：检查电机数组指针、四个电机元素与 IMU 指针均非空 */
	if ((motors == NULL) || (imu == NULL)) {
		return ERR_PARAM;
	}
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		if (motors[i] == NULL) {
			return ERR_PARAM;
		}
	}

	/* 2：检查麦轮几何参数与逐轮方向符号，非法则保持未初始化 */
	if ((MecanumKinematics_Check_Geometry(&s_geometry) != ERR_NONE) ||
	    !chassis_odometry_dir_sign_valid()) {
		s_odom.initialized = false;
		return ERR_PARAM;
	}

	/* 3：保存接口，位姿清零，下一拍 Get_Pose 只建立增量基线 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		s_odom.motors[i] = motors[i];
		s_odom.pending_delta_rev[i] = 0.0f;
	}
	s_odom.imu = imu;
	s_odom.pose.x_mm = 0.0f;
	s_odom.pose.y_mm = 0.0f;
	s_odom.pose.yaw_deg = 0.0f;
	s_odom.need_delta_baseline = true;
	s_odom.sample_pending = true;
	s_odom.last_update_err = ERR_NONE;
	s_odom.initialized = true;
	return ERR_NONE;
}

/*!
 * @brief 把目标 yaw 写入 IMU 航向零点，保存 x/y 并标记下一拍重新建立增量基线。
 */
error_code_m ChassisOdometry_Set_World_Pose(const MecanumPose_t *pose) {
	ImuAngle_t angle;
	error_code_m err;
	float target_yaw;
	uint8_t i;

	/* 1：检查输入指针与初始化状态 */
	if (pose == NULL) {
		return ERR_PARAM;
	}
	if (!s_odom.initialized) {
		return ERR_STATE;
	}

	/* 2：世界航向零点归 IMU：先读当前 IMU 角度，没有有效帧时不能建立航向基准 */
	err = Imu_Get_Angle(s_odom.imu, &angle);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：把当前航向设成目标 yaw（归一到 [-180,180]），写回 IMU 航向零点 */
	target_yaw = Math_Wrap_Deg180(pose->yaw_deg);
	angle.z_deg = target_yaw;
	err = Imu_Set_Angle(s_odom.imu, &angle);
	if (err != ERR_NONE) {
		return err;
	}

	/* 4：x/y 仍由里程计保存；下一次成功 Get_Pose 丢弃一拍旧轮增量并重新采样 */
	s_odom.pose.x_mm = pose->x_mm;
	s_odom.pose.y_mm = pose->y_mm;
	s_odom.pose.yaw_deg = target_yaw;
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		s_odom.pending_delta_rev[i] = 0.0f;
	}
	s_odom.need_delta_baseline = true; /* 下一次成功 Get_Pose 刷新丢弃一拍旧轮增量 */
	s_odom.sample_pending = true;      /* 使下一次 Get_Pose 重新采样 */
	return ERR_NONE;
}

/*!
 * @brief 向四个电机发起位置查询，并标记下一拍 Get_Pose 允许刷新。
 */
error_code_m ChassisOdometry_Request_Next(void) {
	error_code_m first_err = ERR_NONE;
	error_code_m err;
	uint8_t i;

	/* 1：检查初始化状态 */
	if (!s_odom.initialized) {
		return ERR_STATE;
	}

	/* 2：四个电机都尝试发起查询，记录第一个错误码 */
	for (i = 0U; i < MECANUM_WHEEL_NUM; i++) {
		err = Motor_Request_Position(s_odom.motors[i]);
		if ((err != ERR_NONE) && (first_err == ERR_NONE)) {
			first_err = err;
		}
	}

	/* 3：允许下一拍首次 Get_Pose 刷新位姿 */
	s_odom.sample_pending = true;
	return first_err;
}

/*!
 * @brief 若有挂起的采样则先刷新位姿，再输出缓存的位姿与最近一次刷新结果。
 */
error_code_m ChassisOdometry_Get_Pose(MecanumPose_t *pose) {
	/* 1：检查输出指针与初始化状态 */
	if (pose == NULL) {
		return ERR_PARAM;
	}
	if (!s_odom.initialized) {
		return ERR_STATE;
	}

	/* 2：每个采样周期只刷新一次，后续调用直接返回缓存 */
	if (s_odom.sample_pending) {
		s_odom.last_update_err = chassis_odometry_update_readings();
		s_odom.sample_pending = false;
	}

	/* 3：无论刷新是否成功都输出最近一次有效位姿 */
	*pose = s_odom.pose;
	return s_odom.last_update_err;
}
