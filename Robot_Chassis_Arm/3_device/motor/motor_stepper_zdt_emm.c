/**
 ******************************************************************************
 * @file    motor_stepper_zdt_emm.c
 * @brief   张大头 X42 Emm_V5.0 固件协议实现（CAN 经典帧格式，扩展帧 ID）。
 *
 * 串口自由协议帧：Addr | 功能码 | 数据 ... | 0x6B（多字节大端）。
 * CAN 封装：扩展帧 ID = (Addr << 8) | 包序号，数据域去掉首字节 Addr。
 * 接收侧：CAN 回调只做简单格式判断并把原始 0x36 应答帧存入子类缓存，
 *         数值解析推迟到 Motor_ReadPosition()。
 ******************************************************************************
 */

#include "motor_stepper_zdt_emm.h"
#include <math.h>

#define ZDT_EMM_FUNC_SPEED         0xF6U
#define ZDT_EMM_FUNC_READ_POS      0x36U
#define ZDT_EMM_CHECKSUM           0x6BU

#define ZDT_EMM_MAX_RPM            3000.0f
#define ZDT_EMM_RAW_MAX_1RPM       3000L  /* S_Vel_IS=Disable：raw = RPM */
#define ZDT_EMM_RAW_MAX_0P1RPM     30000L /* S_Vel_IS=Enable：raw = 0.1 RPM */
#define ZDT_EMM_COUNTS_PER_REV     65536.0f

static error_code_t emm_set_speed(Motor *motor, float speed_rpm)
{
    Motor_StepperZDT_Emm *self = container_of(motor, Motor_StepperZDT_Emm, base.base);
    uint8_t  dir;
    uint8_t  frame[7];
    float    magnitude;
    float    scale;
    long     raw;
    long     raw_max;

    if (speed_rpm != speed_rpm) /* NaN */
    {
        return ERR_PARAM;
    }

    if (speed_rpm > ZDT_EMM_MAX_RPM)
    {
        speed_rpm = ZDT_EMM_MAX_RPM;
    }
    else if (speed_rpm < -ZDT_EMM_MAX_RPM)
    {
        speed_rpm = -ZDT_EMM_MAX_RPM;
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

    /* 统一 RPM 输入，0.1 RPM 等协议精度换算全部在子类内部完成 */
    scale   = self->config.s_vel_is_enable ? 10.0f : 1.0f;
    raw_max = self->config.s_vel_is_enable ? ZDT_EMM_RAW_MAX_0P1RPM : ZDT_EMM_RAW_MAX_1RPM;
    raw     = lroundf(magnitude * scale);
    if (raw < 0L)
    {
        raw = 0L;
    }
    if (raw > raw_max)
    {
        raw = raw_max;
    }

    /* F6 | DIR | VEL_H | VEL_L | ACC | SYNC | 6B -> CAN 数据 7 字节（ID 已含节点地址） */
    frame[0] = ZDT_EMM_FUNC_SPEED;
    frame[1] = dir;
    frame[2] = (uint8_t)(((uint16_t)raw >> 8) & 0xFFU);
    frame[3] = (uint8_t)((uint16_t)raw & 0xFFU);
    frame[4] = self->config.acc_gear;
    frame[5] = 0x00U; /* SYNC：立即执行 */
    frame[6] = ZDT_EMM_CHECKSUM;
    return Motor_CAN_SendFrame(&self->base, self->node_id, frame, (uint8_t)sizeof(frame));
}

static error_code_t emm_request_position(Motor *motor)
{
    Motor_StepperZDT_Emm *self = container_of(motor, Motor_StepperZDT_Emm, base.base);
    uint8_t frame[2];

    /* 只发送 0x36 查询，不等待应答；应答进接收缓存，由 Motor_ReadPosition 解析。 */
    frame[0] = ZDT_EMM_FUNC_READ_POS;
    frame[1] = ZDT_EMM_CHECKSUM;
    return Motor_CAN_SendFrame(&self->base, self->node_id, frame, (uint8_t)sizeof(frame));
}

error_code_t Motor_StepperZDT_Emm_OnRxFrame(Motor_StepperZDT_Emm *self,
                                            uint32_t can_id, const uint8_t *data, uint8_t len)
{
    uint8_t i;

    if ((self == NULL) || (data == NULL))
    {
        return ERR_PARAM;
    }

    /* 简单格式判断：CAN 扩展帧 ID = (节点地址 << 8) | 包序号，位置应答包序号为 0 */
    if (len != ZDT_EMM_POS_FRAME_LEN)
    {
        return ERR_DATA;
    }
    if ((can_id & 0xFFU) != 0x00U)
    {
        return ERR_DATA;
    }
    if ((uint8_t)((can_id >> 8) & 0xFFU) != self->node_id)
    {
        return ERR_DATA;
    }

    /* CAN 数据域（已去掉地址）：36 | SIGN | POS[4] | 6B */
    if ((data[0] != ZDT_EMM_FUNC_READ_POS) ||
        (data[1] > 0x01U) ||
        (data[6] != ZDT_EMM_CHECKSUM))
    {
        return ERR_DATA;
    }

    /* 原样存入子类缓存（单槽，后来帧覆盖旧帧），全部字节写完后再置新帧标志 */
    for (i = 0U; i < ZDT_EMM_POS_FRAME_LEN; i++)
    {
        self->rx_frame[i] = data[i];
    }
    self->rx_frame_new = true;
    return ERR_NONE;
}

/* 读取时解析原始帧为 32 位补码计数编码：Emm 65536 count = 电机轴一圈。 */
static bool emm_decode_raw_code(const uint8_t *frame, uint32_t *raw_code)
{
    uint32_t mag;

    if ((frame == NULL) || (raw_code == NULL) ||
        (frame[0] != ZDT_EMM_FUNC_READ_POS) ||
        (frame[1] > 0x01U) ||
        (frame[6] != ZDT_EMM_CHECKSUM))
    {
        return false;
    }

    mag = ((uint32_t)frame[2] << 24) |
          ((uint32_t)frame[3] << 16) |
          ((uint32_t)frame[4] << 8)  |
          ((uint32_t)frame[5]);

    /* 符号 + 幅值 → 模 2^32 补码编码（负数取 0 - mag） */
    *raw_code = (frame[1] == 0x01U) ? (uint32_t)(0U - mag) : mag;
    return true;
}

/* 有新帧时在临界区拷出并交基类更新连续计数与增量；无新帧时 delta 清 0。 */
static error_code_t emm_take_position(Motor *motor)
{
    Motor_StepperZDT_Emm *self = container_of(motor, Motor_StepperZDT_Emm, base.base);
    uint8_t  frame[ZDT_EMM_POS_FRAME_LEN];
    uint32_t primask;
    bool     has_new = false;
    uint8_t  i;
    uint32_t raw_code;

    motor->delta_rev = 0.0f;

    primask = __get_PRIMASK();
    __disable_irq();
    if (self->rx_frame_new)
    {
        for (i = 0U; i < ZDT_EMM_POS_FRAME_LEN; i++)
        {
            frame[i] = self->rx_frame[i];
        }
        self->rx_frame_new = false;
        has_new            = true;
    }
    __set_PRIMASK(primask);

    if (!has_new)
    {
        return ERR_NONE;
    }
    if (!emm_decode_raw_code(frame, &raw_code))
    {
        return ERR_DATA;
    }
    if (!Motor_UpdatePositionCode(motor, raw_code, ZDT_EMM_COUNTS_PER_REV))
    {
        return ERR_DATA;
    }
    return ERR_NONE;
}

static error_code_t emm_read_position(Motor *motor, float *position_rev)
{
    error_code_t err = emm_take_position(motor);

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

static error_code_t emm_read_delta(Motor *motor, float *delta_rev)
{
    error_code_t err = emm_take_position(motor);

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

static const MotorOps emm_ops =
{
    .SetSpeed        = emm_set_speed,
    .RequestPosition = emm_request_position,
    .ReadPosition    = emm_read_position,
    .ReadDelta       = emm_read_delta,
};

error_code_t Motor_StepperZDT_Emm_Init(Motor_StepperZDT_Emm *self,
                                       hal_fdcan_handle_t *bus,
                                       uint8_t node_id,
                                       const Motor_StepperZDT_EmmConfig_t *config)
{
    error_code_t ret;

    if ((self == NULL) || (bus == NULL) || (config == NULL) || (node_id == 0U))
    {
        return ERR_PARAM;
    }

    ret = Motor_CAN_Init(&self->base, bus);
    if (ret != ERR_NONE)
    {
        return ret;
    }

    self->node_id       = node_id;
    self->config        = *config;
    self->rx_frame_new  = false;
    self->base.base.ops = &emm_ops;
    return ERR_NONE;
}
