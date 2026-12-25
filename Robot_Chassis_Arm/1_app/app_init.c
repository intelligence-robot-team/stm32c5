/**
 ******************************************************************************
 * @file    app_init.c
 * @brief   应用层初始化：任务创建与调度器启动。
 ******************************************************************************
 */

#include "app_init.h"
#include "control_task.h"
#include "command_task.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include "device_handles.h"
#include "motion.h"
#include "time_service.h"
#include "FreeRTOS.h"
#include "task.h"

error_code_t App_Init(HostLink *host)
{
    if (Time_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (ChassisControl_Init(g_motor) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (ChassisOdometry_Init(g_motor, g_imu) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (Motion_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }
    /* CommandTask_Init 初始化命令 Topic，ControlTask_Init 初始化反馈 Topic；
     * 两个任务的订阅都在各自任务入口完成，因此 Init 顺序不互相依赖。 */
    if (CommandTask_Init(host) != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (ControlTask_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }

    vTaskStartScheduler();
    return ERR_FAIL; /* 仅当调度器启动失败（如堆不足）才会走到这里 */
}
