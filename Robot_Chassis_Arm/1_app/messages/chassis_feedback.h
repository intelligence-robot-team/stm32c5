/*!
 * @file    chassis_feedback.h
 * @brief   应用遥测快照：control_task 组装，command_task 读取并回传上位机。
 *
 * 传递机制为双缓冲 + 序号：单写者写非活动槽后临界区切换索引，读者在临界区内
 * 拷出活动槽，不会读到拼接中的半新半旧数据。
 */

#ifndef CHASSIS_FEEDBACK_H
#define CHASSIS_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>
#include "error_code.h"
#include "mecanum_types.h"
#include "motion_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 一个控制周期内的底盘遥测快照：位姿、输出速度与各阶段错误码。
 */
typedef struct {
	uint32_t stamp_ms;          /*!< 组装时刻，单位 ms。 */
	MecanumPose_t pose;         /*!< 世界系位姿（里程计）。 */
	MecanumVelocity_t velocity; /*!< 本周期统一输出给底盘的车体速度。 */
	error_code_m odom_err;      /*!< 本周期读取里程计/IMU 的返回值。 */
	error_code_m request_err;   /*!< 本周期末尾请求下一次里程计的返回值。 */
	error_code_m control_err;   /*!< 本周期运动计算/电机输出的返回值。 */
	bool cmd_active;            /*!< 当前是否处于非 STOP 控制模式。 */
	MotionCmdType_m cmd_mode; /*!< 当前控制模式（STOP / MOVE / HEADING / WORLD / BODY）。 */
} Chassis_Feedback_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 发布一份遥测快照（仅 control_task 调用）。
 * @param feedback 待发布的快照；为空时不做任何事。
 * @return None
 */
void ChassisFeedback_Publish(const Chassis_Feedback_t *feedback);

/*!
 * @brief 读取最新发布的遥测快照。
 * @param out_feedback 输出最新快照。
 * @return true：已拷出最新快照；false：从未发布过或 out_feedback 为空。
 */
bool ChassisFeedback_Get_Latest(Chassis_Feedback_t *out_feedback);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_FEEDBACK_H */
