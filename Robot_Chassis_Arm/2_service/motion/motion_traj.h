/*!
 * @file    motion_traj.h
 * @brief   MOVE_TO_POSE 参考轨迹生成器（内部接口，只供 motion.c 使用）。
 *
 * 从规划起点到目标位姿，平移与航向各自生成一条确定性梯形速度剖面；
 * 每个周期推进一步，给出参考位置、参考速度与参考加速度，供运动控制做前馈。
 * 本模块只生成参考量，不读取里程计、不写电机，也不做反馈修正。
 *
 * 目标位姿由调用者在规划和每一步推进时作为参数传入，本模块不保存目标。
 */

#ifndef MOTION_TRAJ_H
#define MOTION_TRAJ_H

#include <stdbool.h>
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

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

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 清零并初始化参考轨迹：从当前位姿出发，规划到目标位姿的平移与航向梯形剖面。
 *        起终点距离或航向差小于阈值时，对应剖面直接标记为已完成。
 * @param tr 参考轨迹状态，内容会被整体重置。
 * @param current 规划起点位姿（通常取自里程计）。
 * @param target 目标位姿，调用期间只读取内容。
 * @return None
 */
void MotionTraj_Plan(MotionTraj_t *tr, const MecanumPose_t *current, const MecanumPose_t *target);

/*!
 * @brief 推进参考轨迹一个控制周期：平移与航向各自受限推进，到达终点时吸附到目标并结束。
 * @param tr 参考轨迹状态，须已通过 MotionTraj_Plan() 初始化。
 * @param target 目标位姿，应与规划时传入的一致。
 * @param dt_s 控制周期，单位 s。
 * @return None
 */
void MotionTraj_Step(MotionTraj_t *tr, const MecanumPose_t *target, float dt_s);

/*!
 * @brief 查询参考轨迹是否已全部走完（平移与航向剖面都已结束）。
 * @param tr 参考轨迹状态。
 * @return true 平移与航向都已完成；false 仍有未完成的剖面。
 */
bool MotionTraj_Is_Done(const MotionTraj_t *tr);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_TRAJ_H */
