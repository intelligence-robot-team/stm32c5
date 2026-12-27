/*!
 * @file    motion_traj.c
 * @brief   MOVE_TO_POSE 参考轨迹生成器实现：平移与航向各自的确定性梯形速度剖面。
 *
 * 平移剖面沿“规划起点 → 目标位置”的直线推进，航向剖面沿最短角差推进；
 * 两者互相独立，速度上界取“最大速度”与“按剩余量能刹住的速度 sqrt(2*a*rem)”的较小值，
 * 再按加速度限幅逐步逼近。目标位姿由调用者传入，本文件不访问运动服务的状态。
 */

#include "motion_traj.h"
#include "motion_config.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
#define MOTION_TRAJ_POS_EPS_MM (1e-3f)       /*!< 平移剖面终点吸附阈值，单位 mm。 */
#define MOTION_TRAJ_YAW_EPS_DEG (1e-3f)      /*!< 航向剖面终点吸附阈值，单位 deg。 */
#define MOTION_TRAJ_YAW_STEP_EPS_DEG (1e-4f) /*!< 航向单步到达判定阈值，单位 deg。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 推进平移参考剖面一步：v_ref 受 v_max 与制动距离 sqrt(2*a*rem) 约束，加速度限幅 a*dt。
 */
static void motion_traj_step_translation(MotionTraj_t *tr, const MecanumPose_t *target,
                                         float dt_s) {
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
		tr->ref_x_mm = target->x_mm;
		tr->ref_y_mm = target->y_mm;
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
		tr->ref_x_mm = target->x_mm;
		tr->ref_y_mm = target->y_mm;
	} else {
		tr->s_mm += step;
		tr->ref_x_mm = tr->start_x_mm + tr->dir_x * tr->s_mm;
		tr->ref_y_mm = tr->start_y_mm + tr->dir_y * tr->s_mm;
	}
}

/*!
 * @brief 推进航向参考剖面一步：沿最短方向，角加速度/角速度限幅，同样按 sqrt(2*alpha*rem) 制动。
 */
static void motion_traj_step_yaw(MotionTraj_t *tr, const MecanumPose_t *target, float dt_s) {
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
	rem = Math_Wrap_Deg180(target->yaw_deg - tr->yaw_ref_deg);
	abs_rem = fabsf(rem);
	if (abs_rem <= MOTION_TRAJ_YAW_EPS_DEG) {
		tr->yaw_ref_deg = target->yaw_deg;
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
		tr->yaw_ref_deg = target->yaw_deg;
		tr->wz_ref_deg_s = 0.0f;
		tr->alpha_ref_deg_s2 = 0.0f;
		tr->yaw_done = true;
	} else {
		tr->yaw_ref_deg = Math_Wrap_Deg180(tr->yaw_ref_deg + yaw_inc);
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 清零轨迹状态，以当前位姿为参考起点，规划到目标位姿的平移与航向梯形剖面。
 */
void MotionTraj_Plan(MotionTraj_t *tr, const MecanumPose_t *current, const MecanumPose_t *target) {
	float dx = target->x_mm - current->x_mm;
	float dy = target->y_mm - current->y_mm;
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
	dyaw = Math_Wrap_Deg180(target->yaw_deg - current->yaw_deg);
	if (fabsf(dyaw) <= MOTION_TRAJ_YAW_EPS_DEG) {
		tr->yaw_ref_deg = target->yaw_deg;
		tr->wz_ref_deg_s = 0.0f;
		tr->yaw_done = true;
	} else {
		tr->yaw_ref_deg = Math_Wrap_Deg180(current->yaw_deg);
		tr->wz_ref_deg_s = 0.0f;
		tr->yaw_done = false;
	}
}

/*!
 * @brief 依次推进平移剖面与航向剖面一个控制周期。
 */
void MotionTraj_Step(MotionTraj_t *tr, const MecanumPose_t *target, float dt_s) {
	/* 1：推进平移参考剖面 */
	motion_traj_step_translation(tr, target, dt_s);

	/* 2：推进航向参考剖面 */
	motion_traj_step_yaw(tr, target, dt_s);
}

/*!
 * @brief 判断平移与航向剖面是否都已结束。
 */
bool MotionTraj_Is_Done(const MotionTraj_t *tr) {
	return tr->trans_done && tr->yaw_done;
}
