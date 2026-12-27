/*!
 * @file    board_config.h
 * @brief   D08.27 控制板+底板（Control J31 ↔ Base J30）的板级参数。
 */

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 宏定义 =================================================*/
/* 四轮顺序 L0 / L1 / R0 / R1；FDCAN2 经典 CAN，节点 1~4。 */
#define BOARD_MOTOR_COUNT (4U)      /*!< 电机数量。 */
#define BOARD_MOTOR_NODE_ID_L0 (1U) /*!< 左前电机节点 ID。 */
#define BOARD_MOTOR_NODE_ID_L1 (2U) /*!< 左后电机节点 ID。 */
#define BOARD_MOTOR_NODE_ID_R0 (3U) /*!< 右前电机节点 ID。 */
#define BOARD_MOTOR_NODE_ID_R1 (4U) /*!< 右后电机节点 ID。 */

/* 必须与 X42S 驱动器菜单一致：Emm 固件，默认 1 RPM/count、无加速度曲线。 */
#define BOARD_MOTOR_S_VEL_IS_ENABLE false /*!< 驱动器是否启用 S 形速度曲线。 */
#define BOARD_MOTOR_ACC_GEAR (0U)         /*!< 驱动器加速度档位。 */

/* 上位机当前暂定协议：FDCAN1，标准帧 0x100，8 字节，环形接收 8 帧。 */
#define BOARD_HOST_CMD_CAN_ID (0x100U)            /*!< 上位机下行帧 CAN ID。 */
#define BOARD_HOST_CMD_CAN_MASK (0x7FFU)          /*!< 标准帧 ID 掩码。 */
#define BOARD_HOST_CMD_FRAME_LEN (8U)             /*!< 下行帧长度，单位 byte。 */
#define BOARD_HOST_CMD_EXT_MODE (0U)              /*!< 0 表示只收标准帧。 */
#define BOARD_HOST_CMD_RX_MODE (CAN_RX_MODE_RING) /*!< 接收槽位缓冲模式。 */
#define BOARD_FDCAN_RX_DATA_MAX (64U)             /*!< FDCAN 单帧数据区上限，HAL 接收缓冲不得小于此值。 */

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CONFIG_H */
