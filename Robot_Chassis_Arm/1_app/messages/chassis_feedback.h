/**
 ******************************************************************************
 * @file    chassis_feedback.h
 * @brief   应用遥测快照：chassis_task 组装，其他任务读取。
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
#include "chassis_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t      stamp_ms;   /* 组装时刻 ms */
    MecanumPose_t pose;       /* 世界系位姿（里程计） */
    error_code_t  odom_err;   /* 本周期 ChassisOdometry_Update 返回值 */
    bool          cmd_active; /* 本周期是否在执行新鲜底盘命令 */
    ChassisMode_t cmd_mode;   /* cmd_active 为真时有效 */
} Chassis_Feedback_t;

/* 发布快照（仅 chassis_task 调用）。 */
void ChassisFeedback_Publish(const Chassis_Feedback_t *feedback);

/* 读取最新快照；从未发布过返回 false。 */
bool ChassisFeedback_GetLatest(Chassis_Feedback_t *out_feedback);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_FEEDBACK_H */
