/*!
 * @file    motion.c
 * @brief   运动控制服务实现：位姿闭环（梯形参考轨迹前馈 + 参考跟踪反馈）、
 *          航向+前向速度、世界系速度三种模式。
 *
 * MOVE_TO_POSE：Motion_Set_Mode() 只保存目标，不做规划；下一次 Motion_Calc() 传入的
 * 本拍位姿作为规划起点，由 motion_traj 生成确定性梯形参考轨迹。每个周期先推进参考轨迹
 * （前馈速度 + 速度环滞后补偿），再用“参考位姿 − 里程计位姿”的小增益反馈做修正，
 * 合成世界系速度后按当前航向旋转为车体系速度。
 */

#include "motion.h"
#include "motion_config.h"
#include "motion_traj.h"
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
	PidController_t pid_yaw;          /*!< 角度环（HEADING_SPEED 使用）。 */
	MotionTraj_t traj;                /*!< MOVE_TO_POSE 参考轨迹。 */
	bool traj_planned;                /*!< MOVE_TO_POSE 轨迹是否已按本拍位姿规划。 */
	bool initialized;                 /*!< 是否已完成 Init。 */
} MotionState_t;

/*================================================= 内部静态变量 =================================================*/
static MotionState_t s_motion; /*!< 运动控制服务唯一的运行状态实例。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 复位模式、目标、直通速度与参考轨迹（不动 PID 增益）。
 */
static void motion_reset_state(void) {
	/* 1：切 IDLE 并清空全部目标 */
	s_motion.mode = MOTION_MODE_IDLE;
	s_motion.target_pose = (MecanumPose_t){0.0f, 0.0f, 0.0f};
	s_motion.target_vx = 0.0f;
	s_motion.target_vy = 0.0f;
	s_motion.target_yaw = 0.0f;
	s_motion.world_velocity = (MecanumVelocity_t){0.0f, 0.0f, 0.0f};

	/* 2：复位参考轨迹并标记未规划 */
	memset(&s_motion.traj, 0, sizeof(s_motion.traj));
	s_motion.traj_planned = false;

	/* 3：已初始化时复位航向环历史，避免跨模式残留 */
	if (s_motion.initialized) {
		Pid_Reset(&s_motion.pid_yaw);
	}
}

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

	/* 1：到位判定：参考轨迹已规划完，且实际位姿进入到位容差，则输出零速度并置 IDLE */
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
	motion_output_set(out, vx_body, vy_body, wz_deg_s * MOTION_DEG2RAD);
	return ERR_NONE;
}

/*!
 * @brief 按当前模式计算本拍车体系速度（不读里程计、不写电机）。
 */
static error_code_m motion_compute_output(const MecanumPose_t *pose, float dt_s,
                                          MecanumVelocity_t *out) {
	error_code_m err;

	/* 1：检查周期、输出指针与初始化状态 */
	if ((pose == NULL) || !(dt_s > 0.0f) || (out == NULL)) {
		return ERR_PARAM;
	}
	if (!s_motion.initialized) {
		return ERR_STATE;
	}

	/* 2：先清零输出，再按当前模式计算 */
	motion_output_set(out, 0.0f, 0.0f, 0.0f);

	switch (s_motion.mode) {
	case MOTION_MODE_IDLE:
		return ERR_NONE;

	case MOTION_MODE_MOVE_TO_POSE:
		/* 首次计算时用本拍位姿作为规划起点（Set_Mode 只设目标，不读位姿） */
		if (!s_motion.traj_planned) {
			MotionTraj_Plan(&s_motion.traj, pose, &s_motion.target_pose);
			s_motion.traj_planned = true;
		}
		err = motion_move_to_pose_step(pose, dt_s, out);
		return err;

	case MOTION_MODE_HEADING_SPEED: {
		float eyaw = Math_Wrap_Deg180(s_motion.target_yaw - pose->yaw_deg);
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
		                     pose->yaw_deg, &vx_body, &vy_body);
		motion_output_set(out, vx_body, vy_body, wz);
		return ERR_NONE;
	}

	default:
		s_motion.mode = MOTION_MODE_IDLE;
		return ERR_STATE;
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 初始化航向环 PID，并复位模式、目标与参考轨迹。
 */
error_code_m Motion_Init(void) {
	error_code_m err;

	/* 1：初始化航向环 PID，输出限幅为最大角速度 */
	err = Pid_Init(&s_motion.pid_yaw, MOTION_PID_YAW_KP, MOTION_PID_YAW_KI, MOTION_PID_YAW_KD,
	               -MOTION_MAX_ANGULAR_DEG_S, MOTION_MAX_ANGULAR_DEG_S);
	if (err != ERR_NONE) {
		s_motion.initialized = false;
		return err;
	}

	/* 2：标记初始化完成并复位运行状态 */
	s_motion.initialized = true;
	motion_reset_state();
	return ERR_NONE;
}

/*!
 * @brief 设置运动模式与目标；参数非法时不改动当前状态。
 */
error_code_m Motion_Set_Mode(const MotionSetpoint_t *setpoint) {
	/* 1：检查参数指针与初始化状态 */
	if (setpoint == NULL) {
		return ERR_PARAM;
	}
	if (!s_motion.initialized) {
		return ERR_STATE;
	}

	/* 2：按模式设置目标；非 IDLE 切换前先复位上一模式的状态 */
	switch (setpoint->mode) {
	case MOTION_MODE_IDLE:
		motion_reset_state();
		return ERR_NONE;

	case MOTION_MODE_MOVE_TO_POSE:
		/* 目标位姿先取出并归一，避免复位后丢失入参 */
		{
			float x_mm = setpoint->u.pose.x_mm;
			float y_mm = setpoint->u.pose.y_mm;
			float yaw_deg = Math_Wrap_Deg180(setpoint->u.pose.yaw_deg);

			motion_reset_state();
			s_motion.target_pose.x_mm = x_mm;
			s_motion.target_pose.y_mm = y_mm;
			s_motion.target_pose.yaw_deg = yaw_deg;
			s_motion.mode = MOTION_MODE_MOVE_TO_POSE;
		}
		return ERR_NONE;

	case MOTION_MODE_HEADING_SPEED: {
		float vx_mm_s = setpoint->u.heading.vx_mm_s;
		float vy_mm_s = setpoint->u.heading.vy_mm_s;
		float heading_deg = setpoint->u.heading.heading_deg;
		float speed;

		/* NaN 与自身不相等，任一参数为 NaN 即非法 */
		if ((vx_mm_s != vx_mm_s) || (vy_mm_s != vy_mm_s) || (heading_deg != heading_deg)) {
			return ERR_PARAM;
		}

		/* 车体平移速度矢量按最大模长限幅，方向保持不变（斜向不超速） */
		speed = sqrtf(vx_mm_s * vx_mm_s + vy_mm_s * vy_mm_s);
		if (speed > MOTION_MAX_LINEAR_MM_S) {
			float scale = MOTION_MAX_LINEAR_MM_S / speed;

			vx_mm_s *= scale;
			vy_mm_s *= scale;
		}

		motion_reset_state();
		s_motion.target_vx = vx_mm_s;
		s_motion.target_vy = vy_mm_s;
		s_motion.target_yaw = Math_Wrap_Deg180(heading_deg);
		s_motion.mode = MOTION_MODE_HEADING_SPEED;
		return ERR_NONE;
	}

	case MOTION_MODE_WORLD_VELOCITY:
		/* 目标速度先取出，避免复位后丢失入参 */
		{
			MecanumVelocity_t world_velocity = setpoint->u.world_velocity;

			motion_reset_state();
			s_motion.world_velocity = world_velocity;
			s_motion.mode = MOTION_MODE_WORLD_VELOCITY;
		}
		return ERR_NONE;

	default:
		return ERR_PARAM;
	}
}

/*!
 * @brief 按当前模式计算本拍车体系速度；mode 非空时回填计算后的当前模式。
 */
error_code_m Motion_Calc(const MecanumPose_t *pose, float dt_s, MecanumVelocity_t *velocity,
                         MotionMode_m *mode) {
	error_code_m err = ERR_NONE;

	/* 1：计算并输出 */
	err = motion_compute_output(pose, dt_s, velocity);

	/* 2：按需回填当前模式（即使返回错误也返回真实状态，便于调用者观测） */
	if (mode != NULL) {
		*mode = s_motion.mode;
	}
	return err;
}
