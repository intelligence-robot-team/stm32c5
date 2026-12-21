/**
 ******************************************************************************
 * @file    motor_can.c
 * @brief   CAN 电机中间基类实现：复用 Can 的槽位订阅与发送接口。
 ******************************************************************************
 */

#include "motor_can.h"

error_code_t Motor_CAN_Init(Motor_CAN *self, Can *can, uint8_t node_id)
{
    error_code_t ret;

    if ((self == NULL) || (can == NULL) || (node_id == 0U))
    {
        return ERR_PARAM;
    }

    ret = Motor_Init(&self->base);
    if (ret != ERR_OK)
    {
        return ret;
    }

    /*
     * 电机槽沿用原单槽语义：只保留最新一帧。
     * 原 OnRxFrame 的 ID 校验（节点地址 + 包序号 0）改由 Can 槽位的软件过滤完成；
     * ZDT 功能码/符号/校验字节仍由叶子在 ReadPosition 里读时解析。
     */
    ret = Can_Subscribe(can, (uint32_t)node_id << 8, 0x0000FFFFU, 1U,
                        CAN_RX_MODE_SINGLE, &self->rx_slot);
    if (ret != ERR_OK)
    {
        return ret;
    }

    self->can     = can;
    self->node_id = node_id;
    return ERR_OK;
}
