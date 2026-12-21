/**
 ******************************************************************************
 * @file    motor.h
 * @brief   电机设备抽象基类：初始化、设置速度、请求/读取位置。
 ******************************************************************************
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "container_of.h"
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 设备层单位约定（所有子类对外一致）：
 *   速度  Motor_SetSpeed / speed_rpm ：RPM（电机轴转/分）
 *   位置  Motor_ReadPosition / position_rev ：圈（rev，电机轴累计转数，带符号）
 * 协议内部的 0.1 RPM、65536 count/rev、3600 count/rev 等换算全部封装在子类内部。
 *
 * 位置读取流程（异步请求 + 读时解析）：
 *   Motor_RequestPosition() 只发 0x36 查询；
 *   BSP 的 CAN 接收回调调 Can_PushRxFrame，驱动做槽位过滤并拷入 Can 槽位缓冲；
 *   Motor_ReadPosition() 经 Ops 转发给子类：用 Can_Read 取自己的帧后做 ZDT 解析并更新缓存，
 *   读比写快（没有新帧）时沿用上一周期缓存；从未收到有效帧时返回 ERR_NO_DATA。
 */
typedef struct Motor Motor;

typedef struct
{
    error_code_t (*SetSpeed)(Motor *self, float speed_rpm);
    error_code_t (*RequestPosition)(Motor *self);                   /* 发送 0x36 查询，应答异步进缓冲 */
    error_code_t (*ReadPosition)(Motor *self, float *position_rev); /* 读时解析最新帧并更新缓存 */
} MotorOps;

struct Motor
{
    const MotorOps *ops;            /* 唯一接口表，由具体子类 Init 绑定 */
    float           position_rev;   /* 基类缓存：最近一次解析成功的累计电机轴转数 */
    bool            position_valid; /* 缓存是否已有有效值 */
};

/* 独立初始化函数：不进入 Ops 表，由中间类初始化时直接按名字调用。 */
error_code_t Motor_Init(Motor *self);

/* 对外统一接口：判空并转发到基类 Ops 表。 */
error_code_t Motor_SetSpeed(Motor *self, float speed_rpm);
error_code_t Motor_RequestPosition(Motor *self);
error_code_t Motor_ReadPosition(Motor *self, float *position_rev);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
