/**
 ******************************************************************************
 * @file    board_internal.h
 * @brief   BSP 内部对象：仅供 board_callback.c 路由接收数据。
 ******************************************************************************
 */

#ifndef BOARD_INTERNAL_H
#define BOARD_INTERNAL_H

#include "can.h"
#include "imu_atk.h"

extern Can     g_board_host_can;
extern Can     g_board_motor_can;
extern Imu_ATK g_board_imu;

#endif /* BOARD_INTERNAL_H */
