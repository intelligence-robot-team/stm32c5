/*!
 * @file    device_handles.h
 * @brief   向上层公开的设备基类句柄；只依赖 3_device 抽象接口，不依赖 BSP。
 *
 * 多个编译单元都会 include 本头文件：用 weak / selectany 保证链接器只保留一份
 * 对象实例，无需额外 .c 或 extern。由 BSP 的 Board_Init() 成功后填写。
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

/*================================================= 宏定义 =================================================*/
#if defined(_MSC_VER)
#define DEVICE_HANDLES_VAR __declspec(selectany) /*!< MSVC 下的 weak 等价写法。 */
#else
#define DEVICE_HANDLES_VAR __attribute__((weak)) /*!< GCC 下的 weak 属性。 */
#endif

/*================================================= 全局变量 =================================================*/
DEVICE_HANDLES_VAR HostLink_t *g_host_link = NULL; /*!< 上位机链路基类句柄。 */
DEVICE_HANDLES_VAR Imu_t *g_imu = NULL;            /*!< IMU 基类句柄。 */
DEVICE_HANDLES_VAR Motor_t *g_motor[MECANUM_WHEEL_NUM] = {
    0}; /*!< 四轮电机基类句柄，序 L0/L1/R0/R1。 */
DEVICE_HANDLES_VAR void (*g_host_rx_notify)(void) =
    NULL; /*!< 主机 CAN1 收帧回调，由 command_task 注册。 */

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_HANDLES_H */
