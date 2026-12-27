/*!
 * @file    board_init.c
 * @brief   D08.27 真机 BSP 组合根：建对象、注句柄、初始化 Device / Service。
 */

#include "board_init.h"
#include "board_internal.h"
#include "board_config.h"
#include "device_handles.h"
#include "host_link_can.h"
#include "motor_stepper_zdt_emm.h"
#include "mx_fdcan1.h"
#include "mx_fdcan2.h"
#include "mx_usart6.h"

/*================================================= 全局变量 =================================================*/
Can_t g_board_host_can;  /*!< 上位机 CAN（FDCAN1）。 */
Can_t g_board_motor_can; /*!< 电机 CAN（FDCAN2）。 */
Imu_ATK_t g_board_imu;   /*!< 正点原子 IMU 实例。 */

/*================================================= 内部静态变量 =================================================*/
static Motor_StepperZDT_Emm_t s_motors[BOARD_MOTOR_COUNT]; /*!< 四轮电机对象。 */
static HostLinkCAN_t s_host_link;                          /*!< 上位机 CAN 链路对象。 */

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 依次初始化电机总线、四轮电机、上位机链路与 IMU，并把基类指针填入句柄。
 */
error_code_m Board_Init(void) {
	const Motor_StepperZDT_EmmConfig_t cfg = {
	    .s_vel_is_enable = BOARD_MOTOR_S_VEL_IS_ENABLE,
	    .acc_gear = BOARD_MOTOR_ACC_GEAR,
	};
	const uint8_t node_ids[BOARD_MOTOR_COUNT] = {
	    BOARD_MOTOR_NODE_ID_L0,
	    BOARD_MOTOR_NODE_ID_L1,
	    BOARD_MOTOR_NODE_ID_R0,
	    BOARD_MOTOR_NODE_ID_R1,
	};
	uint8_t host_slot;
	uint8_t i;

	/* 1：初始化电机总线并对四轮逐个绑定节点，写入电机句柄 */
	if (Can_Init(&g_board_motor_can, mx_fdcan2_gethandle()) != ERR_NONE) {
		return ERR_FAIL;
	}
	for (i = 0U; i < BOARD_MOTOR_COUNT; i++) {
		if (Motor_StepperZDT_Emm_Init(&s_motors[i], &g_board_motor_can, node_ids[i], &cfg) !=
		    ERR_NONE) {
			return ERR_FAIL;
		}
		g_motor[i] = &s_motors[i].base.base;
	}

	/* 2：初始化上位机总线并订阅下行命令帧，再创建 CAN 链路子类 */
	if (Can_Init(&g_board_host_can, mx_fdcan1_gethandle()) != ERR_NONE) {
		return ERR_FAIL;
	}
	if (Can_Subscribe(&g_board_host_can, BOARD_HOST_CMD_CAN_ID, BOARD_HOST_CMD_CAN_MASK,
	                  BOARD_HOST_CMD_EXT_MODE, BOARD_HOST_CMD_FRAME_LEN, BOARD_HOST_CMD_RX_MODE,
	                  &host_slot) != ERR_NONE) {
		return ERR_FAIL;
	}
	if (HostLink_CAN_Init(&s_host_link, &g_board_host_can, host_slot) != ERR_NONE) {
		return ERR_FAIL;
	}
	g_host_link = &s_host_link.base;

	/* 3：初始化 IMU 并写入句柄 */
	if (Imu_ATK_Init(&g_board_imu, mx_usart6_uart_gethandle()) != ERR_NONE) {
		return ERR_FAIL;
	}
	g_imu = &g_board_imu.base;
	return ERR_NONE;
}
