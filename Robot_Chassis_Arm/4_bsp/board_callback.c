/*!
 * @file    board_callback.c
 * @brief   D08.27 真机 BSP：HAL 接收回调到 Can 槽位 / IMU 双缓冲的路由。
 */

#include "board_internal.h"
#include "device_handles.h"
#include "mx_fdcan1.h"
#include "mx_fdcan2.h"
#include "mx_usart6.h"
#include "stm32_hal.h"

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief FDCAN RX FIFO0 回调：把已到达的帧写入对应 Can 槽位，上位机总线再通知命令任务。
 */
void HAL_FDCAN_RxFifo0Callback(hal_fdcan_handle_t *hfdcan, uint32_t rx_fifo0_interrupts) {
	hal_fdcan_rx_header_t header;
	uint8_t data[CAN_DATA_MAX];
	bool host = (hfdcan == mx_fdcan1_gethandle());
	Can_t *can = host ? &g_board_host_can : &g_board_motor_can;
	uint32_t fill;
	uint32_t i;

	(void)rx_fifo0_interrupts;

	/* 1：取当前 FIFO 填充级别，逐帧读出并推入 Can 槽位 */
	(void)HAL_FDCAN_GetRxFifoFillLevel(hfdcan, HAL_FDCAN_RX_FIFO_0, &fill);
	for (i = 0U; i < fill; i++) {
		if (HAL_FDCAN_GetReceivedMessage(hfdcan, HAL_FDCAN_RX_FIFO_0, &header, data) != HAL_OK) {
			break;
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
	Imu_ATK_On_Rx(&g_board_imu, g_board_imu.dma_buf, (uint16_t)size_byte);
	(void)HAL_UART_ReceiveToIdle_DMA(huart, g_board_imu.dma_buf, IMU_ATK_DMA_BUF_SIZE);
}
