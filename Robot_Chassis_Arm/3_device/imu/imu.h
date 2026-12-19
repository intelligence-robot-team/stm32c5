/**
 ******************************************************************************
 * @file    imu.h
 * @brief   IMU 设备抽象基类：初始化、读取角度、设置偏移。
 ******************************************************************************
 */

#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "container_of.h"
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float x_deg; /* roll  */
    float y_deg; /* pitch */
    float z_deg; /* yaw，底盘航向使用 */
} ImuAngle_t;

typedef struct IMU IMU;

typedef struct
{
    error_code_t (*GetAngle)(IMU *self, ImuAngle_t *angle);
    error_code_t (*SetAngle)(IMU *self, const ImuAngle_t *angle);
} ImuOps;

struct IMU
{
    const ImuOps *ops;      /* 唯一接口表，由具体子类 Init 绑定 */
    ImuAngle_t    offset_deg; /* 所有子类共有的三轴置偏量 */
};

/* 独立初始化函数：清空 ops 与 offset_deg，不进入 ImuOps 表。 */
error_code_t Imu_Init(IMU *self);

/* 对外接口：判空并转发 Ops 表。 */
error_code_t Imu_GetAngle(IMU *self, ImuAngle_t *angle);
error_code_t Imu_SetAngle(IMU *self, const ImuAngle_t *angle);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
