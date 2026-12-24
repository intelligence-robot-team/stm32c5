/**
 ******************************************************************************
 * @file    motor_stepper_zdt_internal.h
 * @brief   ZDT Emm / X 叶子驱动共享的内部实现，不对外暴露、不进入 Motor 基类接口。
 *
 * 仅被 motor_stepper_zdt_emm.c / motor_stepper_zdt_x.c include。
 ******************************************************************************
 */

#ifndef MOTOR_STEPPER_ZDT_INTERNAL_H
#define MOTOR_STEPPER_ZDT_INTERNAL_H

#include "motor.h"

/* 解析出新的 0x36 位置计数后更新连续位置/增量（只在叶子内部使用）。
 * raw_code 为驱动器位置计数的 32 位补码编码（正=幅值，负=0-mag），
 * counts_per_rev 为该固件每圈计数（Emm 65536，X 3600）。
 * 首次调用建立基线；之后用无符号模 2^32 差值累加到 total_counts，
 * 并更新 position_rev / delta_rev / position_valid。 */
static inline bool zdt_update_position_code(Motor *self, uint32_t raw_code,
                                            float counts_per_rev)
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

#endif /* MOTOR_STEPPER_ZDT_INTERNAL_H */
