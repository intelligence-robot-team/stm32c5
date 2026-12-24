/**
 ******************************************************************************
 * @file    motor_stepper_zdt_x.c
 * @brief   张大头 X42 X 固件协议实现（CAN 经典帧格式，扩展帧 ID）。
 *
 * 串口自由协议帧：Addr | 功能码 | 数据 ... | 0x6B（多字节大端）。
 * CAN 封装：扩展帧 ID = (Addr << 8) | 包序号，数据域去掉首字节 Addr。
 * 速度帧 9 字节（CAN 数据 8 字节），单位为 0.1 RPM。
 * 发送时叶子直接组 CanFrame 调 Can_Write；接收用 Can_Read 从自己的槽位取 CanFrame，
 * 本文件读时做 ZDT 的 0x36/符号/0x6B 校验，模块内部做连续计数与增量。
 ******************************************************************************
 */

#include "motor_stepper_zdt_x.h"
#include <math.h>

#define ZDT_X_FUNC_SPEED        0xF6U
#define ZDT_X_FUNC_READ_POS     0x36U
#define ZDT_X_CHECKSUM          0x6BU

#define ZDT_X_MAX_RPM           3000.0f
#define ZDT_X_RAW_MAX           30000L   /* 0.1 RPM/count */
#define ZDT_X_COUNTS_PER_REV    3600.0f  /* 0.1° / count */

/* 解析出新的 0x36 位置计数后更新连续位置/增量（仅本叶子内部使用）。
 * raw_code 为驱动器位置计数的 32 位补码编码（正=幅值，负=0-mag）。 */
static bool x_update_position_code(Motor *self, uint32_t raw_code)
{
    if (self == NULL)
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
        self->delta_rev      = (float)delta_counts / ZDT_X_COUNTS_PER_REV;
    }

    self->position_rev   = (float)self->total_counts / ZDT_X_COUNTS_PER_REV;
    self->position_valid = true;
    return true;
}

static error_code_t x_set_speed(Motor *motor, float speed_rpm)
{
    Motor_StepperZDT_X *self = container_of(motor, Motor_StepperZDT_X, base.base);
    uint8_t  dir;
    CanFrame frame;
    float    magnitude;
    long     raw;

    if (speed_rpm != speed_rpm) /* NaN */
    {
        return ERR_PARAM;
    }

    if (speed_rpm > ZDT_X_MAX_RPM)
    {
        speed_rpm = ZDT_X_MAX_RPM;
    }
    else if (speed_rpm < -ZDT_X_MAX_RPM)
    {
        speed_rpm = -ZDT_X_MAX_RPM;
    }

    if (speed_rpm < 0.0f)
    {
        dir       = 0x01U; /* CCW */
        magnitude = -speed_rpm;
    }
    else
    {
        dir       = 0x00U; /* CW */
        magnitude = speed_rpm;
    }

    /* 统一 RPM 输入，0.1 RPM 协议单位在内部换算 */
    raw = lroundf(magnitude * 10.0f);
    if (raw < 0L)
    {
        raw = 0L;
    }
    if (raw > ZDT_X_RAW_MAX)
    {
        raw = ZDT_X_RAW_MAX;
    }

    /* F6 | DIR | ACC_H | ACC_L | VEL_H | VEL_L | SYNC | 6B -> CAN 数据 8 字节
     * 注意 X 固件加速度在前、速度在后，与 Emm 相反。 */
    frame.id       = (uint32_t)self->base.node_id << 8; /* 包序号固定 0 */
    frame.extended = 1U;
    frame.len      = 8U;
    frame.data[0]  = ZDT_X_FUNC_SPEED;
    frame.data[1]  = dir;
    frame.data[2]  = (uint8_t)((self->config.acc_rpm_per_s >> 8) & 0xFFU);
    frame.data[3]  = (uint8_t)(self->config.acc_rpm_per_s & 0xFFU);
    frame.data[4]  = (uint8_t)(((uint16_t)raw >> 8) & 0xFFU);
    frame.data[5]  = (uint8_t)((uint16_t)raw & 0xFFU);
    frame.data[6]  = 0x00U; /* SYNC：立即执行 */
    frame.data[7]  = ZDT_X_CHECKSUM;
    return Can_Write(self->base.can, &frame);
}

static error_code_t x_request_position(Motor *motor)
{
    Motor_StepperZDT_X *self = container_of(motor, Motor_StepperZDT_X, base.base);
    CanFrame frame;

    /* 只发送 0x36 查询，不等待应答；应答进接收缓存，由 Motor_ReadEncoderPosition 解析。 */
    frame.id       = (uint32_t)self->base.node_id << 8; /* 包序号固定 0 */
    frame.extended = 1U;
    frame.len      = 2U;
    frame.data[0]  = ZDT_X_FUNC_READ_POS;
    frame.data[1]  = ZDT_X_CHECKSUM;
    return Can_Write(self->base.can, &frame);
}

/* 读取时解析 CanFrame 的 ZDT 数据域为 32 位补码计数编码：X 固件 3600 count = 电机轴一圈。 */
static bool x_decode_raw_code(const CanFrame *frame, uint32_t *raw_code)
{
    uint32_t mag;

    if ((frame == NULL) || (raw_code == NULL) ||
        (frame->len != ZDT_X_POS_FRAME_LEN) ||
        (frame->data[0] != ZDT_X_FUNC_READ_POS) ||
        (frame->data[1] > 0x01U) ||
        (frame->data[6] != ZDT_X_CHECKSUM))
    {
        return false;
    }

    mag = ((uint32_t)frame->data[2] << 24) |
          ((uint32_t)frame->data[3] << 16) |
          ((uint32_t)frame->data[4] << 8)  |
          ((uint32_t)frame->data[5]);

    /* 符号 + 幅值 → 模 2^32 补码编码（负数取 0 - mag） */
    *raw_code = (frame->data[1] == 0x01U) ? (uint32_t)(0U - mag) : mag;
    return true;
}

/* 有新帧时经 Can_Read 取帧并在模块内部更新连续计数与增量；无新帧时 delta 清 0。 */
static error_code_t x_take_position(Motor *motor)
{
    Motor_StepperZDT_X *self = container_of(motor, Motor_StepperZDT_X, base.base);
    CanFrame     frame;
    error_code_t ret;
    uint32_t     raw_code;

    motor->delta_rev = 0.0f;

    ret = Can_Read(self->base.can, self->base.rx_slot, &frame);
    if (ret == ERR_NO_DATA)
    {
        return ERR_NONE;
    }
    if (ret != ERR_NONE)
    {
        return ret;
    }
    if (!x_decode_raw_code(&frame, &raw_code))
    {
        return ERR_DATA;
    }
    if (!x_update_position_code(motor, raw_code))
    {
        return ERR_DATA;
    }
    return ERR_NONE;
}

static error_code_t x_read_position(Motor *motor, float *position_rev)
{
    error_code_t err = x_take_position(motor);

    if (err != ERR_NONE)
    {
        return err;
    }
    if (!motor->position_valid)
    {
        return ERR_NO_DATA;
    }

    *position_rev = motor->position_rev;
    return ERR_NONE;
}

static error_code_t x_read_delta(Motor *motor, float *delta_rev)
{
    error_code_t err = x_take_position(motor);

    if (err != ERR_NONE)
    {
        return err;
    }
    if (!motor->position_valid)
    {
        return ERR_NO_DATA;
    }

    *delta_rev = motor->delta_rev;
    return ERR_NONE;
}

static const MotorOps x_ops =
{
    .SetSpeed        = x_set_speed,
    .RequestPosition = x_request_position,
    .ReadPosition    = x_read_position,
    .ReadDelta       = x_read_delta,
};

error_code_t Motor_StepperZDT_X_Init(Motor_StepperZDT_X *self,
                                     Can *can,
                                     uint8_t node_id,
                                     const Motor_StepperZDT_XConfig_t *config)
{
    error_code_t ret;

    if ((self == NULL) || (can == NULL) || (config == NULL) || (node_id == 0U))
    {
        return ERR_PARAM;
    }

    ret = Motor_CAN_Init(&self->base, can, node_id);
    if (ret != ERR_NONE)
    {
        return ret;
    }

    self->config        = *config;
    self->base.base.ops = &x_ops;
    return ERR_NONE;
}
