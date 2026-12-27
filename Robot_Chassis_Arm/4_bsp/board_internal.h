/*!
 * @file    board_internal.h
 * @brief   BSP 内部对象：仅供 board_callback.c 路由接收数据。
 */

#ifndef BOARD_INTERNAL_H
#define BOARD_INTERNAL_H

#include "can.h"
#include "imu_atk.h"

/*================================================= 全局变量 =================================================*/
extern Can_t g_board_host_can;  /*!< 上位机 CAN（FDCAN1）。 */
extern Can_t g_board_motor_can; /*!< 电机 CAN（FDCAN2）。 */
extern Imu_ATK_t g_board_imu;   /*!< 正点原子 IMU 实例。 */

#endif /* BOARD_INTERNAL_H */
