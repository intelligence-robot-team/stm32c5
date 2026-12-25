/**
 ******************************************************************************
 * @file    board_config.h
 * @brief   D08.27 控制板+底板（Control J31 ↔ Base J30）的板级参数。
 ******************************************************************************
 */

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 四轮顺序 L0 / L1 / R0 / R1；FDCAN2 经典 CAN，节点 1~4。 */
#define BOARD_MOTOR_COUNT               4U
#define BOARD_MOTOR_NODE_ID_L0          1U
#define BOARD_MOTOR_NODE_ID_L1          2U
#define BOARD_MOTOR_NODE_ID_R0          3U
#define BOARD_MOTOR_NODE_ID_R1          4U

/* 必须与 X42S 驱动器菜单一致：Emm 固件，默认 1 RPM/count、无加速度曲线。 */
#define BOARD_MOTOR_S_VEL_IS_ENABLE     false
#define BOARD_MOTOR_ACC_GEAR            0U

/* 上位机当前暂定协议：FDCAN1，标准帧 0x100，8 字节，环形接收 8 帧。 */
#define BOARD_HOST_CMD_CAN_ID           0x100U
#define BOARD_HOST_CMD_CAN_MASK         0x7FFU
#define BOARD_HOST_CMD_FRAME_LEN        8U
#define BOARD_HOST_CMD_EXT_MODE         0U
#define BOARD_HOST_CMD_RX_MODE          CAN_RX_MODE_RING

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CONFIG_H */
