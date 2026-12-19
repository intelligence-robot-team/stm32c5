/**
 ******************************************************************************
 * @file    motor.c
 * @brief   电机设备抽象基类实现：公共状态与统一接口转发。
 ******************************************************************************
 */

#include "motor.h"

error_code_t Motor_Init(Motor *self)
{
    if (self == NULL)
    {
        return ERR_PARAM;
    }

    self->ops            = NULL;
    self->position_rev   = 0.0f;
    self->position_valid = false;
    return ERR_OK;
}

error_code_t Motor_SetSpeed(Motor *self, float speed_rpm)
{
    if (self == NULL)
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->SetSpeed == NULL))
    {
        return ERR_STATE;
    }

    return self->ops->SetSpeed(self, speed_rpm);
}

error_code_t Motor_RequestPosition(Motor *self)
{
    if (self == NULL)
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->RequestPosition == NULL))
    {
        return ERR_STATE;
    }

    return self->ops->RequestPosition(self);
}

error_code_t Motor_ReadPosition(Motor *self, float *position_rev)
{
    if ((self == NULL) || (position_rev == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->ReadPosition == NULL))
    {
        return ERR_STATE;
    }

    /* 转发给子类：有新帧则解析并更新缓存，无新帧则沿用缓存 */
    return self->ops->ReadPosition(self, position_rev);
}
