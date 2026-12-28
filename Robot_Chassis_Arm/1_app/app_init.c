/*!
 * @file    app_init.c
 * @brief   应用层初始化实现。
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

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 依次初始化时间服务、SystemView、底盘服务、运动服务与两个任务，最后启动调度器。
 */
error_code_m App_Init(void) {
	/* 1：初始化时间服务 */
	if (Time_Init() != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 2：初始化 SystemView 并开始记录。放在 FreeRTOS 内核启动（vTaskStartScheduler）
	 *    之前，使任务创建、Idle/Timer 任务建立等内核事件都能被捕获。
	 *    traceSTART() 由 SEGGER_SYSVIEW_FreeRTOS.h 定义，展开为 SEGGER_SYSVIEW_Conf()；
	 *    因 SEGGER_SYSVIEW_START_ON_INIT 为 0，需随后显式调用 Start() 才真正开始记录 */
	traceSTART();
	SEGGER_SYSVIEW_Start();

	/* 3：初始化底盘控制与里程计服务（句柄由 BSP 填入 device_handles） */
	if (ChassisControl_Init(g_motor) != ERR_NONE) {
		return ERR_FAIL;
	}
	if (ChassisOdometry_Init(g_motor, g_imu) != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 4：初始化运动服务 */
	if (Motion_Init() != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 5：创建两个任务。CommandTask_Init 初始化命令 Topic，ControlTask_Init 初始化
	 *    反馈 Topic；两个任务的订阅都在各自任务入口完成，因此 Init 顺序不互相依赖。 */
	if (CommandTask_Init() != ERR_NONE) {
		return ERR_FAIL;
	}
	if (ControlTask_Init() != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 6：启动调度器；成功后不再返回 */
	vTaskStartScheduler();
	return ERR_FAIL; /* 仅当调度器启动失败（如堆不足）才会走到这里 */
}
