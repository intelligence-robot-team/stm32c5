/*!
 * @file    motor_can.h
 * @brief   CAN 电机中间基类：保存共享 Can 接口、订阅槽位与节点号。
 */

#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#include "motor.h"
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_CAN_POS_FRAME_LEN (7U) /*!< ZDT 位置应答数据域长度（Emm/X 相同）。 */

/*================================================= 类型定义 =================================================*/
typedef struct Motor_CAN Motor_CAN_t;

/*!
 * @brief CAN 电机中间基类对象，在 Motor_t 基础上增加总线、订阅槽位与节点号。
 */
struct Motor_CAN {
	Motor_t base;    /*!< 继承的 Motor 基类，必须是首个成员。 */
	Can_t *can;      /*!< BSP 注入的共享 Can，不拥有总线对象。 */
	uint8_t rx_slot; /*!< 在 Can 槽位表中的订阅槽位号。 */
	uint8_t node_id; /*!< 驱动器节点地址。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化 CAN 电机中间基类：初始化 Motor 基类并订阅位置应答槽位。
 * @param self CAN 电机中间基类对象。
 * @param can BSP 已初始化的共享 Can 对象。
 * @param node_id 驱动器节点地址，不能为 0。
 * @return ERR_NONE 成功；参数非法返回 ERR_PARAM；其余错误码由 Motor_Init 或 Can_Subscribe 返回。
 */
error_code_m Motor_CAN_Init(Motor_CAN_t *self, Can_t *can, uint8_t node_id);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CAN_H */
