/*!
 * @file    motion.c
 * @brief   运动控制服务实现：位姿闭环（梯形参考轨迹前馈 + 参考跟踪反馈）、
 *          航向+前向速度、世界系速度三种模式。
 *
 * MOVE_TO_POSE：规划时从里程计当前位姿出发，由 motion_traj 生成确定性梯形参考轨迹；
 * 每个周期先推进参考轨迹（前馈速度 + 速度环滞后补偿），再用“参考位姿 − 里程计位姿”的
 * 小增益反馈做修正，合成世界系速度后按当前航向旋转为车体系速度。
 */

#include "motion.h"
#include "motion_config.h"
#include "motion_traj.h"
#include "chassis_odometry.h"
#include "pid.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
#define MOTION_PI (3.14159265358979323846f) /*!< 圆周率。 */
#define MOTION_DEG2RAD (MOTION_PI / 180.0f) /*!< 角度（deg）转弧度（rad）的系数。 */

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 运动控制服务运行状态。
 */
typedef struct {
	MotionMode_m mode;                /*!< 当前运动模式。 */
	MecanumPose_t target_pose;        /*!< MOVE_TO_POSE 目标位姿。 */
	float target_vx;                  /*!< HEADING_SPEED 车体前向速度 mm/s。 */
	float target_vy;                  /*!< HEADING_SPEED 车体左向速度 mm/s。 */
	float target_yaw;                 /*!< HEADING_SPEED 目标角度 deg。 */
	MecanumVelocity_t world_velocity; /*!< WORLD_VELOCITY 目标。 */
	PidController_t pid_x; /*!< 保留：原世界 X 位置环（MOVE_TO_POSE 现用参考轨迹）。 */
	PidController_t pid_y;   /*!< 保留：原世界 Y 位置环。 */
	PidController_t pid_yaw; /*!< 角度环（HEADING_SPEED 使用）。 */
	MotionTraj_t traj;       /*!< MOVE_TO_POSE 参考轨迹。 */
	bool initialized;        /*!< 是否已完成 Init。 */
} MotionState_t;

/*================================================= 内部静态变量 =================================================*/
static MotionState_t s_motion; /*!< 运动控制服务唯一的运行状态实例。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 把世界系速度按当前航向旋转成车体系速度，并把线速度矢量限幅到最大模长。
 */
static void motion_world_to_body(float vx_world, float vy_world, float yaw_deg, float *vx_body,
                                 float *vy_body) {
	float yaw_rad = yaw_deg * MOTION_DEG2RAD;
	float c = cosf(yaw_rad);
	float s = sinf(yaw_rad);
	float vx = c * vx_world + s * vy_world;
	float vy = -s * vx_world + c * vy_world;
	float speed = sqrtf(vx * vx + vy * vy);

	/* 1：合速度超过上限时按比例缩小，保持方向不变 */
	if (speed > MOTION_MAX_LINEAR_MM_S) {
		float scale = MOTION_MAX_LINEAR_MM_S / speed;

		vx *= scale;
		vy *= scale;
	}
	*vx_body = vx;
	*vy_body = vy;
}

/*!
 * @brief 把车体系速度三分量写入输出结构。
 */
static void motion_output_set(MecanumVelocity_t *out, float vx_body, float vy_body,
                              float wz_rad_s) {
	out->vx_mm_s = vx_body;
	out->vy_mm_s = vy_body;
	out->wz_rad_s = wz_rad_s;
}

/*!
 * @brief MOVE_TO_POSE 一个控制周期：更新参考轨迹 → 前馈 + 反馈 → 输出车体速度。
 */
static error_code_m motion_move_to_pose_step(const MecanumPose_t *pose, float dt_s,
                                             MecanumVelocity_t *out) {
	MotionTraj_t *tr = &s_motion.traj;
	float ex_target = s_motion.target_pose.x_mm - pose->x_mm;
	float ey_target = s_motion.target_pose.y_mm - pose->y_mm;
	float eyaw_target = Math_Wrap_Deg180(s_motion.target_pose.yaw_deg - pose->yaw_deg);
	float ex_ref;
	float ey_ref;
	float eyaw_ref;
	float corr_x;
	float corr_y;
	float corr_mag;
	float v_ff;
	float wz_ff;
	float vx_world;
	float vy_world;
	float vx_body;
	float vy_body;
	float wz_corr;
	float wz_deg_s;

	/* 1：到位判定：参考轨迹已规划完，且里程计实际位姿进入到位容差，则输出零速度并置 IDLE */
	if (MotionTraj_Is_Done(tr) && (fabsf(ex_target) <= MOTION_POS_TOLERANCE_MM) &&
	    (fabsf(ey_target) <= MOTION_POS_TOLERANCE_MM) &&
	    (fabsf(eyaw_target) <= MOTION_YAW_TOLERANCE_DEG)) {
		s_motion.mode = MOTION_MODE_IDLE;
		out->vx_mm_s = 0.0f;
		out->vy_mm_s = 0.0f;
		out->wz_rad_s = 0.0f;
		return ERR_NONE;
	}

	/* 2：推进参考轨迹（前馈）：平移与航向各自受限梯形剖面 */
	MotionTraj_Step(tr, &s_motion.target_pose, dt_s);

	/* 3：反馈：误差 = 参考位姿（梯形轨迹当前期望值） − 实际位姿（里程计），
	 *    乘小增益并限幅，位置修正按模长缩放，航向修正直接钳位 */
	ex_ref = tr->ref_x_mm - pose->x_mm;
	ey_ref = tr->ref_y_mm - pose->y_mm;
	eyaw_ref = Math_Wrap_Deg180(tr->yaw_ref_deg - pose->yaw_deg);

	corr_x = MOTION_TRAJ_POS_FB_KP * ex_ref;
	corr_y = MOTION_TRAJ_POS_FB_KP * ey_ref;
	corr_mag = sqrtf(corr_x * corr_x + corr_y * corr_y);
	if (corr_mag > MOTION_TRAJ_POS_CORR_MAX_MM_S) {
		float scale = MOTION_TRAJ_POS_CORR_MAX_MM_S / corr_mag;

		corr_x *= scale;
		corr_y *= scale;
	}
	wz_corr = Math_Clamp(MOTION_TRAJ_YAW_FB_KP * eyaw_ref, -MOTION_TRAJ_YAW_CORR_MAX_DEG_S,
	                     MOTION_TRAJ_YAW_CORR_MAX_DEG_S);

	/* 4：前馈（参考速度 + 速度环滞后补偿 tau*dv/dt）+ 反馈，合成世界系速度；
	 *    线速度前馈不倒车，角速度按上限钳位 */
	v_ff = tr->v_ref_mm_s + MOTION_TRAJ_LAG_COMP_S * tr->acc_ref_mm_s2;
	if (v_ff < 0.0f) {
		v_ff = 0.0f; /* 不前馈倒车；末段制动由反馈项处理 */
	}
	wz_ff = tr->wz_ref_deg_s + MOTION_TRAJ_LAG_COMP_S * tr->alpha_ref_deg_s2;
	vx_world = tr->dir_x * v_ff + corr_x;
	vy_world = tr->dir_y * v_ff + corr_y;
	wz_deg_s = Math_Clamp(wz_ff + wz_corr, -MOTION_MAX_ANGULAR_DEG_S, MOTION_MAX_ANGULAR_DEG_S);

	/* 5：世界系速度按当前航向旋转为车体系速度后输出 */
	motion_world_to_body(vx_world, vy_world, pose->yaw_deg, &vx_body, &vy_body);
	out->vx_mm_s = vx_body;
	out->vy_mm_s = vy_body;
	out->wz_rad_s = wz_deg_s * MOTION_DEG2RAD;
	return ERR_NONE;
}

/*!
 * @brief 计算本周期车体系速度输出（不写电机）；IDLE 时输出零速度。
 */
static error_code_m motion_compute_output(float dt_s, MecanumVelocity_t *out) {
	error_code_m err;
	MecanumPose_t pose;

	/* 1：检查周期、输出指针与初始化状态 */
	if (!(dt_s > 0.0f) || (out == NULL)) {
		return ERR_PARAM;
	}
	if (!s_motion.initialized) {
		return ERR_STATE;
	}

	/* 2：统一先取当前世界系位姿（模式 3 只需航向，其他模式需要完整位姿） */
	err = ChassisOdometry_Get_Pose(&pose);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：按当前模式计算车体系速度 */
	switch (s_motion.mode) {
	case MOTION_MODE_IDLE:
		motion_output_set(out, 0.0f, 0.0f, 0.0f);
		return ERR_NONE;

	case MOTION_MODE_MOVE_TO_POSE:
		return motion_move_to_pose_step(&pose, dt_s, out);

	case MOTION_MODE_HEADING_SPEED: {
		float eyaw = Math_Wrap_Deg180(s_motion.target_yaw - pose.yaw_deg);
		float wz_deg_s = Pid_Update_Position(&s_motion.pid_yaw, eyaw, dt_s);

		/* 车体 vx/vy 平移（可前进/后退/横移/斜向），yaw 闭环转到并保持目标角度 */
		motion_output_set(out, s_motion.target_vx, s_motion.target_vy, wz_deg_s * MOTION_DEG2RAD);
		return ERR_NONE;
	}

	case MOTION_MODE_WORLD_VELOCITY: {
		float vx_body;
		float vy_body;
		float wz =
		    Math_Clamp(s_motion.world_velocity.wz_rad_s, -MOTION_MAX_ANGULAR_DEG_S * MOTION_DEG2RAD,
		               MOTION_MAX_ANGULAR_DEG_S * MOTION_DEG2RAD);

		/* 世界系速度按当前航向旋转到车体系后输出，角速度按上限钳位 */
		motion_world_to_body(s_motion.world_velocity.vx_mm_s, s_motion.world_velocity.vy_mm_s,
		                     pose.yaw_deg, &vx_body, &vy_body);
		motion_output_set(out, vx_body, vy_body, wz);
		return ERR_NONE;
	}

	default:
		return ERR_STATE;
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 初始化三个 PID 控制器，并复位模式、目标与参考轨迹。
 */
error_code_m Motion_Init(void) {
	error_code_m err;

	/* 1：初始化世界 X/Y 位置环 PID（保留），输出限幅为车体最大线速度 */
	err = Pid_Init(&s_motion.pid_x, MOTION_PID_X_KP, MOTION_PID_X_KI, MOTION_PID_X_KD,
	               -MOTION_MAX_LINEAR_MM_S, MOTION_MAX_LINEAR_MM_S);
	if (err != ERR_NONE) {
		return err;
	}
	err = Pid_Init(&s_motion.pid_y, MOTION_PID_Y_KP, MOTION_PID_Y_KI, MOTION_PID_Y_KD,
	               -MOTION_MAX_LINEAR_MM_S, MOTION_MAX_LINEAR_MM_S);
	if (err != ERR_NONE) {
		return err;
	}

	/* 2：初始化航向环 PID，输出限幅为最大角速度 */
	err = Pid_Init(&s_motion.pid_yaw, MOTION_PID_YAW_KP, MOTION_PID_YAW_KI, MOTION_PID_YAW_KD,
	               -MOTION_MAX_ANGULAR_DEG_S, MOTION_MAX_ANGULAR_DEG_S);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：复位模式、目标与参考轨迹，标记初始化完成 */
	s_motion.mode = MOTION_MODE_IDLE;
	s_motion.target_pose = (MecanumPose_t){0.0f, 0.0f, 0.0f};
	s_motion.target_vx = 0.0f;
	s_motion.target_vy = 0.0f;
	s_motion.target_yaw = 0.0f;
	s_motion.world_velocity = (MecanumVelocity_t){0.0f, 0.0f, 0.0f};
	memset(&s_motion.traj, 0, sizeof(s_motion.traj));
	s_motion.initialized = true;
	return ERR_NONE;
}

/*!
 * @brief 读取当前里程计位姿，保存目标并规划梯形参考轨迹，切入 MOVE_TO_POSE 模式。
 */
error_code_m Motion_Move_To_Pose(const MecanumPose_t *target_pose) {
	error_code_m err;
	MecanumPose_t current;

	/* 1：检查输入指针与初始化状态 */
	if (target_pose == NULL) {
		return ERR_PARAM;
	}
	if (!s_motion.initialized) {
		return ERR_STATE;
	}

	/* 2：读取当前世界系位姿作为规划起点 */
	err = ChassisOdometry_Get_Pose(&current);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：保存目标（yaw 归一）、复位 PID、规划参考轨迹并切换模式 */
	s_motion.target_pose.x_mm = target_pose->x_mm;
	s_motion.target_pose.y_mm = target_pose->y_mm;
	s_motion.target_pose.yaw_deg = Math_Wrap_Deg180(target_pose->yaw_deg);
	Pid_Reset(&s_motion.pid_x);
	Pid_Reset(&s_motion.pid_y);
	Pid_Reset(&s_motion.pid_yaw);
	MotionTraj_Plan(&s_motion.traj, &current, &s_motion.target_pose);
	s_motion.mode = MOTION_MODE_MOVE_TO_POSE;
	return ERR_NONE;
}

/*!
 * @brief 检查 NaN 后把车体 vx/vy 按合速度限幅，保存目标角度并切入 HEADING_SPEED 模式。
 */
error_code_m Motion_Set_Heading_Speed(float vx_mm_s, float vy_mm_s, float heading_deg) {
	float speed;

	/* 1：检查参数非 NaN（NaN 与自身不相等）与初始化状态 */
	if ((vx_mm_s != vx_mm_s) || (vy_mm_s != vy_mm_s) || (heading_deg != heading_deg)) {
		return ERR_PARAM;
	}
	if (!s_motion.initialized) {
		return ERR_STATE;
	}

	/* 2：车体平移速度矢量按最大模长限幅，方向保持不变（斜向不超速） */
	speed = sqrtf(vx_mm_s * vx_mm_s + vy_mm_s * vy_mm_s);
	if (speed > MOTION_MAX_LINEAR_MM_S) {
		float scale = MOTION_MAX_LINEAR_MM_S / speed;

		vx_mm_s *= scale;
		vy_mm_s *= scale;
	}

	/* 3：保存目标速度与目标航向，复位航向环并切换模式 */
	s_motion.target_vx = vx_mm_s;
	s_motion.target_vy = vy_mm_s;
	s_motion.target_yaw = Math_Wrap_Deg180(heading_deg);
	Pid_Reset(&s_motion.pid_yaw);
	s_motion.mode = MOTION_MODE_HEADING_SPEED;
	return ERR_NONE;
}

/*!
 * @brief 保存世界系目标速度并切入 WORLD_VELOCITY 模式。
 */
error_code_m Motion_Set_World_Velocity(const MecanumVelocity_t *world_velocity) {
	/* 1：检查输入指针与初始化状态 */
	if (world_velocity == NULL) {
		return ERR_PARAM;
	}
	if (!s_motion.initialized) {
		return ERR_STATE;
	}

	/* 2：保存目标并切换模式 */
	s_motion.world_velocity = *world_velocity;
	s_motion.mode = MOTION_MODE_WORLD_VELOCITY;
	return ERR_NONE;
}

/*!
 * @brief 切 IDLE，并在已初始化时复位 PID 与参考轨迹；不写电机。
 */
void Motion_Reset(void) {
	/* 1：切 IDLE */
	s_motion.mode = MOTION_MODE_IDLE;

	/* 2：已初始化时复位 PID 与参考轨迹 */
	if (s_motion.initialized) {
		Pid_Reset(&s_motion.pid_x);
		Pid_Reset(&s_motion.pid_y);
		Pid_Reset(&s_motion.pid_yaw);
		memset(&s_motion.traj, 0, sizeof(s_motion.traj));
	}
}

/*!
 * @brief 判断当前是否为 IDLE 模式。
 */
bool Motion_Is_Done(void) {
	return s_motion.mode == MOTION_MODE_IDLE;
}

/*!
 * @brief 返回当前运动模式。
 */
MotionMode_m Motion_Get_Mode(void) {
	return s_motion.mode;
}

/*!
 * @brief 按当前模式计算本周期车体系速度，只输出不写电机。
 */
error_code_m Motion_Update_Velocity(float dt_s, MecanumVelocity_t *out_velocity) {
	/* 1：检查输出指针 */
	if (out_velocity == NULL) {
		return ERR_PARAM;
	}

	/* 2：计算并输出 */
	return motion_compute_output(dt_s, out_velocity);
}
