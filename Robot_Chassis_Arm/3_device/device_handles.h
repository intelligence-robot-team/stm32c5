/*!
 * @file    device_handles.h
 * @brief   向上层公开的设备基类句柄；只依赖 3_device 抽象接口，不依赖 BSP。
 *
 * 这些句柄统一在 device_handles.c 中强定义，本头文件只提供 extern 声明。
 * 由 BSP 的 Board_Init() 成功后填写；其它层 include 本头即可直接使用。
 */

#ifndef DEVICE_HANDLES_H
#define DEVICE_HANDLES_H

#include <stddef.h>
#include "host_link.h"
#include "imu.h"
#include "mecanum_types.h"
#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 全局变量 =================================================*/
extern HostLink_t *g_host_link;             /*!< 上位机链路基类句柄。 */
extern Imu_t *g_imu;                        /*!< IMU 基类句柄。 */
extern Motor_t *g_motor[MECANUM_WHEEL_NUM]; /*!< 四轮电机基类句柄，序 L0/L1/R0/R1。 */
extern void (*g_host_rx_notify)(void); /*!< 主机 CAN1 收帧回调，由 command_task 注册。 */

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_HANDLES_H */
