/*!
 * @file    device_handles.c
 * @brief   设备层公开基类句柄的唯一定义。
 *
 * 由 BSP 的 Board_Init() 成功初始化设备后写入；其它层只 include device_handles.h
 * 使用 extern 声明，不在头文件中用 weak/selectany 重复定义。
 */

#include "device_handles.h"

/*================================================= 全局变量 =================================================*/
HostLink_t *g_host_link = NULL;               /*!< 上位机链路基类句柄。 */
Imu_t *g_imu = NULL;                          /*!< IMU 基类句柄。 */
Motor_t *g_motor[MECANUM_WHEEL_NUM] = {NULL}; /*!< 四轮电机基类句柄，序 L0/L1/R0/R1。 */
void (*g_host_rx_notify)(void) = NULL; /*!< 主机 CAN1 收帧回调，由 command_task 注册。 */
