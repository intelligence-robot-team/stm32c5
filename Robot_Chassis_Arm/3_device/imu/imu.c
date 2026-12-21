/**
 ******************************************************************************
 * @file    imu.c
 * @brief   IMU 设备抽象基类实现：公共状态与统一接口转发。
 ******************************************************************************
 */

#include "imu.h"

error_code_t Imu_Init(IMU *self)
{
    if (self == NULL)
    {
        return ERR_PARAM;
    }

    self->ops              = NULL;
    self->offset_deg.x_deg = 0.0f;
    self->offset_deg.y_deg = 0.0f;
    self->offset_deg.z_deg = 0.0f;
    return ERR_NONE;
}

error_code_t Imu_GetAngle(IMU *self, ImuAngle_t *angle)
{
    if ((self == NULL) || (angle == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->GetAngle == NULL))
    {
        return ERR_STATE;
    }

    return self->ops->GetAngle(self, angle);
}

error_code_t Imu_SetAngle(IMU *self, const ImuAngle_t *angle)
{
    if ((self == NULL) || (angle == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->SetAngle == NULL))
    {
        return ERR_STATE;
    }

    return self->ops->SetAngle(self, angle);
}
