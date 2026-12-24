/**
 ******************************************************************************
 * @file    motor.c
 * @brief   电机设备抽象基类实现：公共状态、位置连续计数与统一接口转发。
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
    self->delta_rev      = 0.0f;
    self->total_counts   = 0;
    self->last_raw_code  = 0U;
    self->have_raw       = false;
    return ERR_NONE;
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

error_code_t Motor_ReadEncoderPosition(Motor *self, float *position_rev)
{
    if ((self == NULL) || (position_rev == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->ReadPosition == NULL))
    {
        return ERR_STATE;
    }

    /* 转发给子类：有新帧则解析并更新连续位置，无新帧则沿用缓存 */
    return self->ops->ReadPosition(self, position_rev);
}

error_code_t Motor_ReadEncoderDelta(Motor *self, float *delta_rev)
{
    if ((self == NULL) || (delta_rev == NULL))
    {
        return ERR_PARAM;
    }
    if ((self->ops == NULL) || (self->ops->ReadDelta == NULL))
    {
        return ERR_STATE;
    }

    /* 转发给子类：有新帧时 delta 为相对上次新帧的增量，无新帧为 0 */
    return self->ops->ReadDelta(self, delta_rev);
}

bool Motor_UpdatePositionCode(Motor *self, uint32_t raw_code, float counts_per_rev)
{
    if ((self == NULL) || !(counts_per_rev > 0.0f))
    {
        return false;
    }

    if (!self->have_raw)
    {
        /* 首次有效帧：以驱动器当前计数建立连续累计基线，本帧增量为 0 */
        self->total_counts   = (int64_t)(int32_t)raw_code;
        self->last_raw_code  = raw_code;
        self->have_raw       = true;
        self->delta_rev      = 0.0f;
    }
    else
    {
        /* 无符号模 2^32 差值：跨零、驱动器计数回绕自动吸收；
         * 只要单次真实增量绝对值 < 2^31 count，结果就是正确增量。 */
        int32_t delta_counts = (int32_t)(uint32_t)(raw_code - self->last_raw_code);

        self->total_counts  += (int64_t)delta_counts;
        self->last_raw_code  = raw_code;
        self->delta_rev      = (float)delta_counts / counts_per_rev;
    }

    self->position_rev   = (float)self->total_counts / counts_per_rev;
    self->position_valid = true;
    return true;
}
