/**
 ******************************************************************************
 * @file    app_init.c
 * @brief   应用层初始化与 FreeRTOS 系统钩子实现。
 ******************************************************************************
 */

#include "app_init.h"
#include "topics.h"
#include "chassis_task.h"
#include "motion_control_task.h"
#include "command_task.h"
#include "time_service.h"
#include "FreeRTOS.h"
#include "task.h"

error_code_t App_Init(void)
{
    if (Time_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (Topics_Init() != PUBSUB_OK)
    {
        return ERR_FAIL;
    }
    if (ChassisTask_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (MotionControlTask_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }
    if (CommandTask_Init() != ERR_NONE)
    {
        return ERR_FAIL;
    }

    vTaskStartScheduler();
    return ERR_FAIL; /* 仅当调度器启动失败（如堆不足）才会走到这里 */
}

/* 栈溢出钩子（configCHECK_FOR_STACK_OVERFLOW = 2）：关中断停机，等待看门狗/复位 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* 动态内存分配失败钩子（configUSE_MALLOC_FAILED_HOOK = 1）：关中断停机 */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}
