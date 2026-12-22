/**
 ******************************************************************************
 * @file    motor.h
 * @brief   电机设备抽象基类：初始化、设置速度、请求/读取位置与位置增量。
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
 *   位置  Motor_ReadPosition / position_rev ：圈（rev，电机轴连续累计转数，带符号）
 *   增量  Motor_ReadDelta / delta_rev ：圈（rev，本次新帧相对上次新帧的增量）
 * 协议内部的 0.1 RPM、65536 count/rev、3600 count/rev 等换算全部封装在子类内部。
 *
 * 位置读取流程（异步请求 + 读时解析）：
 *   Motor_RequestPosition() 只发 0x36 查询；
 *   BSP 的 CAN 接收回调调 Can_PushRxFrame，驱动做槽位过滤并拷入 Can 槽位缓冲；
 *   Motor_ReadPosition() / Motor_ReadDelta() 经 Ops 转发给子类：
 *     - 用 Can_Read 取自己的帧；有新帧时解析为 32 位原始计数并交基类做模 2^32 差分，累计到 int64_t 连续计数；
 *     - Motor_ReadPosition 输出连续累计 rev（驱动器的清零/回绕跳变被类内部吸收）；
 *     - Motor_ReadDelta 输出本次新增的 delta_rev（无新帧返回 0，从未有效返回 ERR_NO_DATA）。
 *   读比写快（没有新帧）时沿用上一周期缓存；从未收到有效帧时返回 ERR_NO_DATA。
 */
typedef struct Motor Motor;

typedef struct
{
    error_code_t (*SetSpeed)(Motor *self, float speed_rpm);
    error_code_t (*RequestPosition)(Motor *self);                   /* 发送 0x36 查询，应答异步进缓冲 */
    error_code_t (*ReadPosition)(Motor *self, float *position_rev); /* 读连续累计位置（rev） */
    error_code_t (*ReadDelta)(Motor *self, float *delta_rev);       /* 读本次新帧相对上次的增量（rev） */
} MotorOps;

struct Motor
{
    const MotorOps *ops;            /* 唯一接口表，由具体子类 Init 绑定 */
    float           position_rev;   /* 连续累计电机轴转数（rev），驱动回绕/清零不跳变 */
    bool            position_valid; /* 是否已收到过有效位置帧 */
    float           delta_rev;      /* 最近一次新帧相对上次新帧的增量（rev） */
    int64_t         total_counts;   /* 连续累计计数（int64_t，自身不会溢出） */
    uint32_t        last_raw_code;  /* 上次驱动器原始计数（模 2^32 补码编码） */
    bool            have_raw;       /* 是否已有 last_raw_code 基线 */
};

/* 独立初始化函数：不进入 Ops 表，由中间类初始化时直接按名字调用。 */
error_code_t Motor_Init(Motor *self);

/* 对外统一接口：判空并转发到基类 Ops 表。 */
error_code_t Motor_SetSpeed(Motor *self, float speed_rpm);
error_code_t Motor_RequestPosition(Motor *self);
error_code_t Motor_ReadPosition(Motor *self, float *position_rev);
error_code_t Motor_ReadDelta(Motor *self, float *delta_rev);

/* 供子类在解析出新的 0x36 应答后调用（不进入 Ops）：
 * raw_code 为驱动器位置计数的 32 位补码编码（正=幅值，负=0-mag），
 * counts_per_rev 为该固件每圈计数（Emm 65536，X 3600）。
 * 首次调用建立基线；之后用无符号模 2^32 差值累加到 total_counts，
 * 并更新 position_rev / delta_rev / position_valid。 */
bool Motor_UpdatePositionCode(Motor *self, uint32_t raw_code, float counts_per_rev);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
