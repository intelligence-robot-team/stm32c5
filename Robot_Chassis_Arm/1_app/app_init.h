/**
 ******************************************************************************
 * @file    app_init.h
 * @brief   应用层初始化入口：Topic/Subscriber、控制权仲裁、任务创建与调度器启动。
 ******************************************************************************
 */

#ifndef APP_INIT_H
#define APP_INIT_H

#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化应用层并启动 FreeRTOS 调度器。
 * 前提：设备（Board_Init）与 Service（ChassisControl_Init / ChassisOdometry_Init /
 *       Motion_Init）已初始化完成。
 * 返回：初始化失败返回错误码；调度器启动成功后不返回。 */
error_code_t App_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_INIT_H */
