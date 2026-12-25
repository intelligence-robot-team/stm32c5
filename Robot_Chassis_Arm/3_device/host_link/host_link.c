/**
 ******************************************************************************
 * @file    host_link.c
 * @brief   上位机通信链路设备抽象基类实现：统一接口判空并转发到 Ops 表。
 ******************************************************************************
 */

#include "host_link.h"
#include <stddef.h>

error_code_t HostLink_Init(HostLink *self)
{
    if (self == NULL)
    {
        return ERR_PARAM;
    }

    self->ops = NULL;
    return ERR_NONE;
}

error_code_t HostLink_Read(HostLink *self, CanFrame *frame)
{
    if ((self == NULL) || (frame == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->Read == NULL))
    {
        return ERR_STATE;
    }

    return self->ops->Read(self, frame);
}

error_code_t HostLink_Write(HostLink *self, const CanFrame *frame)
{
    if ((self == NULL) || (frame == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->Write == NULL))
    {
        return ERR_STATE;
    }

    return self->ops->Write(self, frame);
}
