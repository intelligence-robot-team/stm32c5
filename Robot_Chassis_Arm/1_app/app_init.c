/*!
 * @file    app_init.c
 * @brief   应用层初始化与 FreeRTOS 系统钩子实现。
 */

#include "app_init.h"
#include "topics.h"
#include "control_task.h"
#include "command_task.h"
#include "time_service.h"
#include "FreeRTOS.h"
#include "task.h"

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 依次初始化时间服务、Topic、控制任务与命令任务，最后启动调度器。
 */
error_code_m App_Init(void) {
	/* 1：初始化时间服务 */
	if (Time_Init() != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 2：初始化 Topic 与 Subscriber */
	if (Topics_Init() != PUBSUB_OK) {
		return ERR_FAIL;
	}

	/* 3：创建控制任务 */
	if (ControlTask_Init() != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 4：创建命令任务 */
	if (CommandTask_Init() != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 5：启动调度器；成功后不再返回 */
	vTaskStartScheduler();
	return ERR_FAIL; /* 仅当调度器启动失败（如堆不足）才会走到这里 */
}

/*!
 * @brief 栈溢出钩子（configCHECK_FOR_STACK_OVERFLOW = 2）：关中断停机，等待看门狗/复位。
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
	/* 1：忽略钩子参数，不做任何诊断输出 */
	(void)xTask;
	(void)pcTaskName;

	/* 2：关中断并原地死循环停机 */
	taskDISABLE_INTERRUPTS();
	for (;;) {}
}

/*!
 * @brief 动态内存分配失败钩子（configUSE_MALLOC_FAILED_HOOK = 1）：关中断停机。
 */
void vApplicationMallocFailedHook(void) {
	/* 1：关中断并原地死循环停机 */
	taskDISABLE_INTERRUPTS();
	for (;;) {}
}
