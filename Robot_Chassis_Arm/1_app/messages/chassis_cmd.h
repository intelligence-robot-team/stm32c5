/**
 ******************************************************************************
 * @file    chassis_cmd.h
 * @brief   底盘执行命令消息：chassis_task 消费，PubSub 按值广播（LATEST）。
 *
 * 生产者：command_task（遥控 BODY 直通）与 motion_control_task（闭环输出速度）。
 * chassis_task 缓存最后收到的一条命令并持续执行，直到收到新命令；不做超时判断。
 * 访问规则：
 *   1. 先读 mode，再决定读 union 哪个成员，同一周期只读一个；
 *   2. 写者必须把所选成员的每个字段填满（union 不会自动清零残留）。
 ******************************************************************************
 */

#ifndef CHASSIS_CMD_H
#define CHASSIS_CMD_H

#include <stdint.h>
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    CHASSIS_MODE_BODY  = 0, /* 整车速度：走麦轮逆解 */
    CHASSIS_MODE_MOTOR = 1  /* 四轮直控：跳过逆解，直接电机轴 RPM（序 L0/L1/R0/R1） */
} ChassisMode_t;

typedef struct
{
    int32_t vx_mm_s;  /* 前向速度，mm/s */
    int32_t vy_mm_s;  /* 左向速度，mm/s */
    float   wz_rad_s; /* 逆时针角速度，rad/s */
} ChassisBodySpeed_t;

typedef struct
{
    ChassisMode_t mode; /* 先读它，再决定读 union 哪个成员 */
    union
    {
        ChassisBodySpeed_t body;                                /* 仅 CHASSIS_MODE_BODY 有效 */
        float              motor_rpm[MECANUM_WHEEL_NUM];        /* 仅 CHASSIS_MODE_MOTOR 有效 */
    } u;
} ChassisCmd_t;

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CMD_H */
