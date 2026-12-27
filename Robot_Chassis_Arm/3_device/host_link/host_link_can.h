/*!
 * @file    host_link_can.h
 * @brief   CAN 上位机链路子类：保存共享 Can 接口与 BSP 分配的接收槽位。
 */

#ifndef HOST_LINK_CAN_H
#define HOST_LINK_CAN_H

#include "host_link.h"
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief CAN 上位机链路子类：在基类之上追加 Can 对象与接收槽位。
 */
typedef struct {
	HostLink_t base; /*!< 继承 HostLink 基类，必须为首成员。 */
	Can_t *can;      /*!< BSP 已初始化的 Can 对象（不拥有）。 */
	uint8_t slot;    /*!< BSP 通过 Can_Subscribe 分配的接收槽位。 */
} HostLinkCAN_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 子类 Init：调 HostLink_Init 并校验 Can 已绑定且槽位已订阅，再绑定接口表。
 *        不调用 Can_Init/Can_Subscribe（由 BSP 先完成）。
 * @param self 子类对象。
 * @param can BSP 已初始化的 Can 对象。
 * @param slot Can_Subscribe 分配的槽位号。
 * @return ERR_NONE 成功；任一参数为空或槽位越界返回 ERR_PARAM；
 *         槽位尚未订阅返回 ERR_STATE。
 */
error_code_m HostLink_CAN_Init(HostLinkCAN_t *self, Can_t *can, uint8_t slot);

#ifdef __cplusplus
}
#endif

#endif /* HOST_LINK_CAN_H */
