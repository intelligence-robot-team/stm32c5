/**
 ******************************************************************************
 * @file    device_handles.h
 * @brief   向上层公开的设备基类句柄；只依赖 3_device 抽象接口，不依赖 BSP。
 ******************************************************************************
 */

#ifndef DEVICE_HANDLES_H
#define DEVICE_HANDLES_H

#include "host_link.h"
#include "imu.h"
#include "mecanum_types.h"
#include "motor.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 多个编译单元都会 include 本头文件：沿用 topics.h 的 weak / selectany
 * 单实例写法，无需额外 .c 或 extern。由 BSP 的 Board_Init() 成功后填写。 */
#if defined(_MSC_VER)
#define DEVICE_HANDLES_VAR __declspec(selectany)
#else
#define DEVICE_HANDLES_VAR __attribute__((weak))
#endif

DEVICE_HANDLES_VAR HostLink *g_host_link = NULL;
DEVICE_HANDLES_VAR IMU      *g_imu = NULL;
DEVICE_HANDLES_VAR Motor    *g_motor[MECANUM_WHEEL_NUM] = {0};
/* 主机 CAN1 收帧回调：由 command_task 注册，BSP 只负责触发。 */
DEVICE_HANDLES_VAR void (*g_host_rx_notify)(void) = NULL;

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_HANDLES_H */
