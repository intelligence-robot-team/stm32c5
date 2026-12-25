/**
 ******************************************************************************
 * @file    host_link_can.c
 * @brief   CAN 上位机链路子类实现：把 HostLink 读写转发到绑定的 Can 与槽位。
 ******************************************************************************
 */

#include "host_link_can.h"
#include <stddef.h>
#include "container_of.h"

static error_code_t host_link_can_read(HostLink *link, CanFrame *frame)
{
    HostLink_CAN *self = container_of(link, HostLink_CAN, base);

    return Can_Read(self->can, self->slot, frame);
}

static error_code_t host_link_can_write(HostLink *link, const CanFrame *frame)
{
    HostLink_CAN *self = container_of(link, HostLink_CAN, base);

    return Can_Write(self->can, frame);
}

static const HostLinkOps s_host_link_can_ops = {
    .Read  = host_link_can_read,
    .Write = host_link_can_write,
};

error_code_t HostLink_CAN_Init(HostLink_CAN *self, Can *can, uint8_t slot)
{
    error_code_t ret;

    if ((self == NULL) || (can == NULL) || (slot >= CAN_RX_SLOT_MAX))
    {
        return ERR_PARAM;
    }

    ret = HostLink_Init(&self->base);
    if (ret != ERR_NONE)
    {
        return ret;
    }

    self->can  = can;
    self->slot = slot;
    if (!can->rx[slot].used)
    {
        return ERR_STATE; /* 槽位尚未 Can_Subscribe，ops 保持为空 */
    }

    self->base.ops = &s_host_link_can_ops;
    return ERR_NONE;
}
