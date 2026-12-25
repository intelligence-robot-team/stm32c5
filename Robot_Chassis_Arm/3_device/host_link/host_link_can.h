/**
 ******************************************************************************
 * @file    host_link_can.h
 * @brief   CAN 上位机链路子类：保存共享 Can 接口与 BSP 分配的接收槽位。
 ******************************************************************************
 */

#ifndef HOST_LINK_CAN_H
#define HOST_LINK_CAN_H

#include "host_link.h"
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct HostLink_CAN HostLink_CAN;

struct HostLink_CAN
{
    HostLink base;  /* 继承 HostLink 基类 */
    Can     *can;   /* BSP 已初始化的 Can 对象（不拥有） */
    uint8_t  slot;  /* BSP 通过 Can_Subscribe 分配的接收槽位 */
};

/* 子类 Init：调 HostLink_Init(&self->base)，校验 Can 已绑定且槽位已订阅，
 * 再绑定 HostLinkOps。不调用 Can_Init/Can_Subscribe（由 BSP 先完成）。 */
error_code_t HostLink_CAN_Init(HostLink_CAN *self, Can *can, uint8_t slot);

#ifdef __cplusplus
}
#endif

#endif /* HOST_LINK_CAN_H */
