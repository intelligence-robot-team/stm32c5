/*!
 * @file    board_init.c
 * @brief   D08.27 真机 BSP：设备实例、初始化与 HAL 接收回调路由。
 */

#include "board_init.h"
#include "board_config.h"
#include "can.h"
#include "device_handles.h"
#include "host_link_can.h"
#include "imu_atk.h"
#include "motor_stepper_zdt_emm.h"
#include "mx_fdcan1.h"
#include "mx_fdcan2.h"
#include "mx_usart6.h"
#include "stm32_hal.h"
#include <stdbool.h>

/*================================================= 内部静态变量 =================================================*/
static Can_t s_can1;                                       /*!< 上位机 CAN（FDCAN1）。 */
static Can_t s_can2;                                       /*!< 电机 CAN（FDCAN2）。 */
static Imu_ATK_t s_board_imu;                              /*!< 正点原子 IMU 实例。 */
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

	/* FDCAN1 回调会调用 FreeRTOS 的 FromISR API；优先级数值不得小于
	 * FreeRTOSConfig.h 的 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY。 */
	HAL_CORTEX_NVIC_SetPriority(FDCAN1_IT0_IRQn, HAL_CORTEX_NVIC_PREEMP_PRIORITY_5,
	                            HAL_CORTEX_NVIC_SUB_PRIORITY_0);

	/* 1：初始化电机总线并对四轮逐个绑定节点，写入电机句柄 */
	if (Can_Init(&s_can2, mx_fdcan2_gethandle()) != ERR_NONE) {
		return ERR_FAIL;
	}
	for (uint8_t i = 0U; i < BOARD_MOTOR_COUNT; i++) {
		if (Motor_StepperZDT_Emm_Init(&s_motors[i], &s_can2, node_ids[i], &cfg) != ERR_NONE) {
			return ERR_FAIL;
		}
		g_motor[i] = &s_motors[i].base.base;
	}

	/* 2：初始化上位机总线并订阅下行命令帧，再创建 CAN 链路子类 */
	uint8_t host_slot;
	if (Can_Init(&s_can1, mx_fdcan1_gethandle()) != ERR_NONE) {
		return ERR_FAIL;
	}
	if (Can_Subscribe(&s_can1, BOARD_HOST_CMD_CAN_ID, BOARD_HOST_CMD_CAN_MASK,
	                  BOARD_HOST_CMD_EXT_MODE, BOARD_HOST_CMD_FRAME_LEN, BOARD_HOST_CMD_RX_MODE,
	                  &host_slot) != ERR_NONE) {
		return ERR_FAIL;
	}
	if (HostLink_CAN_Init(&s_host_link, &s_can1, host_slot) != ERR_NONE) {
		return ERR_FAIL;
	}
	g_host_link = &s_host_link.base;

	/* 3：初始化 IMU 并写入句柄 */
	if (Imu_ATK_Init(&s_board_imu, mx_usart6_uart_gethandle()) != ERR_NONE) {
		return ERR_FAIL;
	}
	g_imu = &s_board_imu.base;
	return ERR_NONE;
}

/*!
 * @brief FDCAN RX FIFO0 回调：把已到达的帧写入对应 Can 槽位，上位机总线再通知命令任务。
 */
void HAL_FDCAN_RxFifo0Callback(hal_fdcan_handle_t *hfdcan, uint32_t rx_fifo0_interrupts) {
	hal_fdcan_rx_header_t header;
	uint8_t data[BOARD_FDCAN_RX_DATA_MAX];
	bool host = (hfdcan == mx_fdcan1_gethandle());
	Can_t *can = host ? &s_can1 : &s_can2;
	uint32_t fill;
	uint32_t i;

	(void)rx_fifo0_interrupts;

	/* 1：取当前 FIFO 填充级别，逐帧读出并推入 Can 槽位 */
	(void)HAL_FDCAN_GetRxFifoFillLevel(hfdcan, HAL_FDCAN_RX_FIFO_0, &fill);
	for (i = 0U; i < fill; i++) {
		if (HAL_FDCAN_GetReceivedMessage(hfdcan, HAL_FDCAN_RX_FIFO_0, &header, data) != HAL_OK) {
			break;
		}
		/* 当前应用只支持经典 CAN 的 0~8 字节帧；先按 DLC 判断，避免把超长帧交给 Can 槽位。 */
		if (header.b.data_length > CAN_DATA_MAX) {
			continue;
		}
		Can_Push_Rx_Frame(can, header.b.identifier,
		                  (header.b.identifier_type == HAL_FDCAN_ID_EXTENDED) ? 1U : 0U, data,
		                  (uint8_t)header.b.data_length);
	}

	/* 2：上位机总线的帧已入槽位后，通知命令任务读取 */
	if (host && (g_host_rx_notify != NULL)) {
		g_host_rx_notify();
	}
}

/*!
 * @brief USART6 RX DMA + IDLE 收齐一批后：拆帧入双缓冲，同句柄重新挂 DMA。
 */
void HAL_UART_RxCpltCallback(hal_uart_handle_t *huart, uint32_t size_byte,
                             hal_uart_rx_event_types_t rx_event) {
	(void)rx_event;

	/* 1：只处理 USART6（IMU）的完成事件 */
	if (huart != mx_usart6_uart_gethandle()) {
		return;
	}

	/* 2：把本批数据交给 IMU 拆帧，然后重新挂起 ToIdle DMA */
	Imu_ATK_On_Rx(&s_board_imu, s_board_imu.dma_buf, (uint16_t)size_byte);
	(void)HAL_UART_ReceiveToIdle_DMA(huart, s_board_imu.dma_buf, IMU_ATK_DMA_BUF_SIZE);
}
