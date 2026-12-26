/*!
 * @file    motion.c
 * @brief   运动控制服务实现：位姿闭环（梯形参考轨迹前馈 + 参考跟踪反馈）、
 *          航向+前向速度、世界系速度三种模式。
 *
 * MOVE_TO_POSE：规划时从里程计当前位姿出发，平移与航向各自生成确定性梯形参考轨迹；
 * 每个周期先推进参考轨迹（前馈速度 + 速度环滞后补偿），再用“参考位姿 − 里程计位姿”的
 * 小增益反馈做修正，合成世界系速度后按当前航向旋转为车体系速度。
 */

#include "motion.h"
#include "motion_config.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include "pid.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
#define MOTION_PI (3.14159265358979323846f)  /*!< 圆周率。 */
#define MOTION_DEG2RAD (MOTION_PI / 180.0f)  /*!< 角度（deg）转弧度（rad）的系数。 */
#define MOTION_TRAJ_POS_EPS_MM (1e-3f)       /*!< 平移剖面终点吸附阈值，单位 mm。 */
#define MOTION_TRAJ_YAW_EPS_DEG (1e-3f)      /*!< 航向剖面终点吸附阈值，单位 deg。 */
#define MOTION_TRAJ_YAW_STEP_EPS_DEG (1e-4f) /*!< 航向单步到达判定阈值，单位 deg。 */

/*================================================= 类型定义 =================================================*/
/*!
 * @brief MOVE_TO_POSE 参考轨迹状态：确定性梯形剖面（平移 + 航向各自独立受限）。
 */
typedef struct {
	float start_x_mm;       /*!< 发起 MoveToPose 时的里程计位置（规划起点）。 */
	float start_y_mm;       /*!< 规划起点 y。 */
	float dir_x;            /*!< 平移方向单位向量（世界系）。 */
	float dir_y;            /*!< 平移方向单位向量 y 分量。 */
	float line_len_mm;      /*!< 起点到目标直线距离。 */
	float s_mm;             /*!< 参考点沿直线已前进距离 [0, line_len]。 */
	float v_ref_mm_s;       /*!< 参考线速度（带加速/制动约束）。 */
	float acc_ref_mm_s2;    /*!< 参考线加速度（用于速度环滞后前馈补偿）。 */
	float ref_x_mm;         /*!< 当前参考位置（世界系）。 */
	float ref_y_mm;         /*!< 当前参考位置 y。 */
	float yaw_ref_deg;      /*!< 当前参考航向。 */
	float wz_ref_deg_s;     /*!< 参考角速度。 */
	float alpha_ref_deg_s2; /*!< 参考角加速度（用于速度环滞后前馈补偿）。 */
	bool trans_done;        /*!< 平移剖面结束（参考点 = 目标位置）。 */
	bool yaw_done;          /*!< 航向剖面结束（参考航向 = 目标航向）。 */
} MotionTraj_t;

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
 * @brief 组装车体速度并通过底盘控制接口直接下发。
 */
static error_code_m motion_send(float vx_body, float vy_body, float wz_rad_s) {
	MecanumVelocity_t body = {
	    .vx_mm_s = vx_body,
	    .vy_mm_s = vy_body,
	    .wz_rad_s = wz_rad_s,
	};

	return ChassisControl_Set_Body_Velocity(&body);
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
 * @brief 清零并初始化参考轨迹：从当前里程计位姿出发，走到 s_motion.target_pose。
 */
static void motion_traj_plan(const MecanumPose_t *current) {
	MotionTraj_t *tr = &s_motion.traj;
	float dx = s_motion.target_pose.x_mm - current->x_mm;
	float dy = s_motion.target_pose.y_mm - current->y_mm;
	float len = sqrtf(dx * dx + dy * dy);
	float dyaw;

	/* 1：清零轨迹状态，以当前位姿作为参考起点 */
	memset(tr, 0, sizeof(*tr));
	tr->start_x_mm = current->x_mm;
	tr->start_y_mm = current->y_mm;
	tr->ref_x_mm = current->x_mm;
	tr->ref_y_mm = current->y_mm;

	/* 2：平移剖面：起终点距离大于阈值才需要移动，否则直接标记平移完成 */
	if (len > MOTION_TRAJ_POS_EPS_MM) {
		tr->line_len_mm = len;
		tr->dir_x = dx / len;
		tr->dir_y = dy / len;
		tr->trans_done = false;
	} else {
		tr->line_len_mm = 0.0f;
		tr->dir_x = 0.0f;
		tr->dir_y = 0.0f;
		tr->trans_done = true;
	}

	/* 3：航向剖面：目标航向与当前航向差小于阈值则直接完成，否则以当前航向为参考起点 */
	dyaw = Math_Wrap_Deg180(s_motion.target_pose.yaw_deg - current->yaw_deg);
	if (fabsf(dyaw) <= MOTION_TRAJ_YAW_EPS_DEG) {
		tr->yaw_ref_deg = s_motion.target_pose.yaw_deg;
		tr->wz_ref_deg_s = 0.0f;
		tr->yaw_done = true;
	} else {
		tr->yaw_ref_deg = Math_Wrap_Deg180(current->yaw_deg);
		tr->wz_ref_deg_s = 0.0f;
		tr->yaw_done = false;
	}
}

/*!
 * @brief 推进平移参考剖面一步：v_ref 受 v_max 与制动距离 sqrt(2*a*rem) 约束，加速度限幅 a*dt。
 */
static void motion_traj_step_translation(MotionTraj_t *tr, float dt_s) {
	float rem;
	float brake;
	float v_bound;
	float v_step;
	float step;
	float v_old;

	/* 1：平移剖面已结束则保持零速度、零加速度 */
	if (tr->trans_done) {
		tr->v_ref_mm_s = 0.0f;
		tr->acc_ref_mm_s2 = 0.0f;
		return;
	}

	/* 2：参考点已越过终点：吸附到目标并结束平移剖面 */
	rem = tr->line_len_mm - tr->s_mm;
	if (rem <= 0.0f) {
		tr->s_mm = tr->line_len_mm;
		tr->v_ref_mm_s = 0.0f;
		tr->acc_ref_mm_s2 = 0.0f;
		tr->trans_done = true;
		tr->ref_x_mm = s_motion.target_pose.x_mm;
		tr->ref_y_mm = s_motion.target_pose.y_mm;
		return;
	}

	/* 3：按制动距离与最大线速度求速度上界，再按加速度限幅逼近该上界（不低于 0） */
	brake = sqrtf(2.0f * MOTION_TRAJ_MAX_LIN_ACCEL_MM_S2 * rem);
	v_bound = (brake < MOTION_TRAJ_MAX_LINEAR_MM_S) ? brake : MOTION_TRAJ_MAX_LINEAR_MM_S;
	v_step = MOTION_TRAJ_MAX_LIN_ACCEL_MM_S2 * dt_s;
	v_old = tr->v_ref_mm_s;
	tr->v_ref_mm_s += Math_Clamp(v_bound - tr->v_ref_mm_s, -v_step, v_step);
	if (tr->v_ref_mm_s < 0.0f) {
		tr->v_ref_mm_s = 0.0f;
	}
	tr->acc_ref_mm_s2 = (tr->v_ref_mm_s - v_old) / dt_s;

	/* 4：前进一步；若本步即达终点，吸附到目标并结束平移剖面（结束时不再施加惯性补偿） */
	step = tr->v_ref_mm_s * dt_s;
	if (step >= (rem - MOTION_TRAJ_POS_EPS_MM)) {
		tr->s_mm = tr->line_len_mm;
		tr->v_ref_mm_s = 0.0f;
		tr->acc_ref_mm_s2 = 0.0f;
		tr->trans_done = true;
		tr->ref_x_mm = s_motion.target_pose.x_mm;
		tr->ref_y_mm = s_motion.target_pose.y_mm;
	} else {
		tr->s_mm += step;
		tr->ref_x_mm = tr->start_x_mm + tr->dir_x * tr->s_mm;
		tr->ref_y_mm = tr->start_y_mm + tr->dir_y * tr->s_mm;
	}
}

/*!
 * @brief 推进航向参考剖面一步：沿最短方向，角加速度/角速度限幅，同样按 sqrt(2*alpha*rem) 制动。
 */
static void motion_traj_step_yaw(MotionTraj_t *tr, float dt_s) {
	float rem;
	float abs_rem;
	float sign;
	float brake;
	float w_bound;
	float w_step;
	float w_old;
	float yaw_inc;

	/* 1：航向剖面已结束则保持零角速度、零角加速度 */
	if (tr->yaw_done) {
		tr->wz_ref_deg_s = 0.0f;
		tr->alpha_ref_deg_s2 = 0.0f;
		return;
	}

	/* 2：剩余角差小于阈值：吸附到目标航向并结束航向剖面 */
	rem = Math_Wrap_Deg180(s_motion.target_pose.yaw_deg - tr->yaw_ref_deg);
	abs_rem = fabsf(rem);
	if (abs_rem <= MOTION_TRAJ_YAW_EPS_DEG) {
		tr->yaw_ref_deg = s_motion.target_pose.yaw_deg;
		tr->wz_ref_deg_s = 0.0f;
		tr->alpha_ref_deg_s2 = 0.0f;
		tr->yaw_done = true;
		return;
	}

	/* 3：按制动角距离与最大角速度求角速度上界，再按角加速度限幅逼近该上界 */
	sign = (rem >= 0.0f) ? 1.0f : -1.0f;
	brake = sqrtf(2.0f * MOTION_TRAJ_MAX_ANG_ACCEL_DEG_S2 * abs_rem);
	w_bound =
	    sign * ((brake < MOTION_TRAJ_MAX_ANGULAR_DEG_S) ? brake : MOTION_TRAJ_MAX_ANGULAR_DEG_S);
	w_step = MOTION_TRAJ_MAX_ANG_ACCEL_DEG_S2 * dt_s;
	w_old = tr->wz_ref_deg_s;
	tr->wz_ref_deg_s += Math_Clamp(w_bound - tr->wz_ref_deg_s, -w_step, w_step);
	tr->alpha_ref_deg_s2 = (tr->wz_ref_deg_s - w_old) / dt_s;

	/* 4：前进一步；若本步即达目标航向，吸附到目标并结束航向剖面（结束时不再施加惯性补偿） */
	yaw_inc = tr->wz_ref_deg_s * dt_s;
	if (fabsf(yaw_inc) >= (abs_rem - MOTION_TRAJ_YAW_STEP_EPS_DEG)) {
		tr->yaw_ref_deg = s_motion.target_pose.yaw_deg;
		tr->wz_ref_deg_s = 0.0f;
		tr->alpha_ref_deg_s2 = 0.0f;
		tr->yaw_done = true;
	} else {
		tr->yaw_ref_deg = Math_Wrap_Deg180(tr->yaw_ref_deg + yaw_inc);
	}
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
	if (tr->trans_done && tr->yaw_done && (fabsf(ex_target) <= MOTION_POS_TOLERANCE_MM) &&
	    (fabsf(ey_target) <= MOTION_POS_TOLERANCE_MM) &&
	    (fabsf(eyaw_target) <= MOTION_YAW_TOLERANCE_DEG)) {
		s_motion.mode = MOTION_MODE_IDLE;
		out->vx_mm_s = 0.0f;
		out->vy_mm_s = 0.0f;
		out->wz_rad_s = 0.0f;
		return ERR_NONE;
	}

	/* 2：推进参考轨迹（前馈）：平移与航向各自受限梯形剖面 */
	motion_traj_step_translation(tr, dt_s);
	motion_traj_step_yaw(tr, dt_s);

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
	motion_traj_plan(&current);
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
 * @brief 复位运动状态后，在已初始化时立即下发零车体速度。
 */
void Motion_Stop(void) {
	/* 1：复位运动状态 */
	Motion_Reset();

	/* 2：已初始化时下发零速度（忽略下发结果） */
	if (s_motion.initialized) {
		(void)motion_send(0.0f, 0.0f, 0.0f);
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

/*!
 * @brief 旧直接输出接口：计算车体系速度后直接下发给底盘控制（IDLE 时保持不下发）。
 */
error_code_m Motion_Update(float dt_s) {
	MecanumVelocity_t body;
	bool was_idle = s_motion.initialized && (s_motion.mode == MOTION_MODE_IDLE);
	error_code_m err;

	/* 1：按当前模式计算车体系速度 */
	err = motion_compute_output(dt_s, &body);
	if (err != ERR_NONE) {
		return err;
	}

	/* 2：保持旧行为：进入本函数时已是 IDLE 则不下发 */
	if (was_idle) {
		return ERR_NONE;
	}

	/* 3：直接下发给底盘控制 */
	return ChassisControl_Set_Body_Velocity(&body);
}
