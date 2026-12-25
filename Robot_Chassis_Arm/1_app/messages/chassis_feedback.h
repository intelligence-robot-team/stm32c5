/**
 ******************************************************************************
 * @file    chassis_feedback.h
 * @brief   应用遥测快照：control_task 组装，command_task 读取并回传上位机。
 *
 * 传递机制为双缓冲 + 序号：单写者写非活动槽后临界区切换索引，读者在临界区内
 * 拷出活动槽，不会读到拼接中的半新半旧数据。
 ******************************************************************************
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

typedef struct
{
    uint32_t      stamp_ms;   /* 组装时刻 ms */
    MecanumPose_t pose;       /* 世界系位姿（里程计） */
    MecanumVelocity_t velocity; /* 本周期统一输出给底盘的车体速度 */
    error_code_t  odom_err;   /* 本周期读取里程计/IMU 的返回值 */
    error_code_t  request_err; /* 本周期末尾请求下一次里程计的返回值 */
    error_code_t  control_err; /* 本周期运动计算/电机输出的返回值 */
    bool          cmd_active; /* 当前是否处于非 STOP 控制模式 */
    MotionCmdType_t cmd_mode; /* 当前控制模式（STOP / MOVE / HEADING / WORLD / BODY） */
} Chassis_Feedback_t;

/* 发布快照（仅 control_task 调用）。 */
void ChassisFeedback_Publish(const Chassis_Feedback_t *feedback);

/* 读取最新快照；从未发布过返回 false。 */
bool ChassisFeedback_GetLatest(Chassis_Feedback_t *out_feedback);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_FEEDBACK_H */
