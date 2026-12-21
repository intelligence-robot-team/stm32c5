/**
 ******************************************************************************
 * @file    motor_can.c
 * @brief   CAN 电机中间基类实现：总线启动与公共发送辅助。
 ******************************************************************************
 */

#include "motor_can.h"

static uint32_t motor_can_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void motor_can_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

error_code_t Motor_CAN_Init(Motor_CAN *self, hal_fdcan_handle_t *bus)
{
    hal_fdcan_state_t state;

    if ((self == NULL) || (bus == NULL))
    {
        return ERR_PARAM;
    }

    if (Motor_Init(&self->base) != ERR_NONE)
    {
        return ERR_FAIL;
    }

    self->bus = bus;

    /* 时钟、引脚、经典 CAN 参数、过滤器、RX FIFO0 中断与 NVIC 由 CubeMX 生成配置；
     * device Init 只使用传入的句柄启动总线（同一总线多个电机只启动一次）。 */
    state = HAL_FDCAN_GetState(bus);
    if (state == HAL_FDCAN_STATE_ACTIVE)
    {
        return ERR_NONE;
    }
    if (state != HAL_FDCAN_STATE_IDLE)
    {
        return ERR_STATE;
    }
    if (HAL_FDCAN_Start(bus) != HAL_OK)
    {
        return ERR_FAIL;
    }

    return ERR_NONE;
}

error_code_t Motor_CAN_SendFrame(Motor_CAN *self, uint8_t node_id, const uint8_t *data, uint8_t len)
{
    hal_fdcan_tx_header_t header;
    uint32_t primask;
    hal_status_t status;

    if ((self == NULL) || (self->bus == NULL) || (node_id == 0U) || (data == NULL) ||
        (len == 0U) || (len > MOTOR_CAN_FRAME_MAX))
    {
        return ERR_PARAM;
    }

    header.d64 = 0U;
    header.b.identifier         = (uint32_t)node_id << 8; /* 包序号固定 0 */
    header.b.identifier_type    = HAL_FDCAN_ID_EXTENDED;
    header.b.frame_type         = HAL_FDCAN_FRAME_DATA;
    header.b.frame_format       = HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
    header.b.bit_rate_switch    = HAL_FDCAN_BIT_RATE_SWITCH_OFF;
    header.b.data_length        = (hal_fdcan_data_length_code_t)len;
    header.b.event_fifo_control = HAL_FDCAN_TX_EVENTS_FIFO_DISCARD;

    primask = motor_can_irq_save();
    status  = HAL_FDCAN_ReqTransmitMsgFromFIFOQ(self->bus, &header, data);
    motor_can_irq_restore(primask);

    return (status == HAL_OK) ? ERR_NONE : ERR_FAIL;
}
