/**
 ******************************************************************************
 * @file    board_init.c
 * @brief   D08.27 真机 BSP 组合根：建对象、注句柄、初始化 Device / Service。
 ******************************************************************************
 */

#include "board_init.h"
#include "board_internal.h"
#include "board_config.h"
#include "device_handles.h"
#include "mx_fdcan1.h"
#include "mx_fdcan2.h"
#include "mx_usart6.h"
#include "motor_stepper_zdt_emm.h"
#include "host_link_can.h"

Can     g_board_host_can;
Can     g_board_motor_can;
Imu_ATK g_board_imu;

static Motor_StepperZDT_Emm s_motors[BOARD_MOTOR_COUNT];
static HostLink_CAN         s_host_link;

error_code_t Board_Init(void)
{
    const Motor_StepperZDT_EmmConfig_t cfg = {
        .s_vel_is_enable = BOARD_MOTOR_S_VEL_IS_ENABLE,
        .acc_gear        = BOARD_MOTOR_ACC_GEAR,
    };
    const uint8_t node_ids[BOARD_MOTOR_COUNT] = {
        BOARD_MOTOR_NODE_ID_L0, BOARD_MOTOR_NODE_ID_L1,
        BOARD_MOTOR_NODE_ID_R0, BOARD_MOTOR_NODE_ID_R1,
    };
    uint8_t host_slot;
    uint8_t i;

    if (Can_Init(&g_board_motor_can, mx_fdcan2_gethandle()) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    for (i = 0U; i < BOARD_MOTOR_COUNT; i++)
    {
        if (Motor_StepperZDT_Emm_Init(&s_motors[i], &g_board_motor_can,
                                      node_ids[i], &cfg) != ERR_NONE)
        {
            return ERR_FAIL;
        }
        g_motor[i] = &s_motors[i].base.base;
    }

    if (Can_Init(&g_board_host_can, mx_fdcan1_gethandle()) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (Can_Subscribe(&g_board_host_can, BOARD_HOST_CMD_CAN_ID,
                      BOARD_HOST_CMD_CAN_MASK, BOARD_HOST_CMD_EXT_MODE,
                      BOARD_HOST_CMD_FRAME_LEN, BOARD_HOST_CMD_RX_MODE,
                      &host_slot) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (HostLink_CAN_Init(&s_host_link, &g_board_host_can, host_slot) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    g_host_link = &s_host_link.base;

    if (Imu_ATK_Init(&g_board_imu, mx_usart6_uart_gethandle()) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    g_imu = &g_board_imu.base;
    return ERR_NONE;
}
