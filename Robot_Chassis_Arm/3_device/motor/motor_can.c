/*!
 * @file    motor_can.c
 * @brief   CAN 电机中间基类实现：初始化 Motor 基类并订阅共享 Can 的位置应答槽位。
 */

#include "motor_can.h"
#include <stddef.h>

#define MOTOR_CAN_NODE_ID_SHIFT (8U)
#define MOTOR_CAN_ID_MASK (0x0000FFFFU)
#define MOTOR_CAN_EXTENDED (1U)

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 初始化 Motor 基类并为当前节点订阅一个只保留最新帧的位置应答槽位。
 */
error_code_m Motor_CAN_Init(Motor_CAN_t *self, Can_t *can, uint8_t node_id) {
	error_code_m ret;

	/* 1：检查输入参数，节点地址 0 为广播地址，不用于单机对象 */
	if ((self == NULL) || (can == NULL) || (node_id == 0U)) {
		return ERR_PARAM;
	}

	/* 2：初始化 Motor 基类的公共状态 */
	ret = Motor_Init(&self->base);
	if (ret != ERR_NONE) {
		return ret;
	}

	/* 3：订阅本节点的位置应答槽位
     * 只保留最新一帧；扩展帧、节点号匹配、包序号固定 0、数据域长度 7。
     * 长度过滤会挡掉同 ID 的 F6 速度应答（3 字节），避免覆盖未读的 0x36 位置应答；
     * ZDT 功能码、符号与校验字节由叶子在读取时解析。 */
	ret = Can_Subscribe(can, (uint32_t)node_id << MOTOR_CAN_NODE_ID_SHIFT, MOTOR_CAN_ID_MASK,
	                    MOTOR_CAN_EXTENDED, MOTOR_CAN_POS_FRAME_LEN, CAN_RX_MODE_SINGLE,
	                    &self->rx_slot);
	if (ret != ERR_NONE) {
		return ret;
	}

	/* 4：保存共享总线与节点信息 */
	self->can = can;
	self->node_id = node_id;
	return ERR_NONE;
}
