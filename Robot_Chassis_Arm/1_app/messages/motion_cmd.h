/**
 ******************************************************************************
 * @file    motion_cmd.h
 * @brief   运动目标命令消息：motion_control_task 消费（LATEST）。
 *
 * 原 command_task 已移除，当前没有生产者；命令来源（CLI 通讯层）待接入。
 *
 * 状态型命令只在“新命令”时触发一次 Motion_Set* 调用，不重置轨迹/PID。
 * 命令来源每产生一次新的执行意图（第一次、参数变化、或同一目标再执行一次）就把
 * cmd_id 加一；同一次执行意图的重复下发保持 cmd_id 不变。
 * motion_control_task 把“cmd_id、type、参数都相同”视为同一次执行意图的重复下发。
 * 运动任务不做超时判断：命令不会因未收到后续消息而停止，只有新的运动命令、
 * 显式 STOP 或 MoveToPose 到位才改变执行状态。
 ******************************************************************************
 */

#ifndef MOTION_CMD_H
#define MOTION_CMD_H

#include <stdint.h>
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MOTION_CMD_STOP           = 0, /* Motion_Stop() */
    MOTION_CMD_MOVE_TO_POSE   = 1, /* 世界系位姿闭环 */
    MOTION_CMD_HEADING_SPEED  = 2, /* 车体平移 + 航向保持 */
    MOTION_CMD_WORLD_VELOCITY = 3  /* 世界系速度 */
} MotionCmdType_t;

typedef struct
{
    float vx_mm_s;     /* 车体前向速度，mm/s */
    float vy_mm_s;     /* 车体左向速度，mm/s */
    float heading_deg; /* 目标航向，deg */
} MotionHeadingSpeed_t;

typedef struct
{
    MotionCmdType_t type;
    uint32_t        cmd_id;   /* 新命令编号：每次新的执行意图 +1；同一次意图的重复下发保持不变 */
    union
    {
        MecanumPose_t        pose;           /* MOVE_TO_POSE */
        MotionHeadingSpeed_t heading;        /* HEADING_SPEED */
        MecanumVelocity_t    world_velocity; /* WORLD_VELOCITY */
    } u;
} MotionCmd_t;

#ifdef __cplusplus
}
#endif

#endif /* MOTION_CMD_H */
