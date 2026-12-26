/*!
 * @file    app_init.h
 * @brief   应用层初始化入口：Topic/Subscriber、任务创建与调度器启动。
 */

#ifndef APP_INIT_H
#define APP_INIT_H

#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @brief 初始化应用层并启动 FreeRTOS 调度器。
 *        前提：设备（Board_Init）与 Service（ChassisControl_Init / ChassisOdometry_Init /
 *        Motion_Init）已初始化完成。
 * @return 初始化失败返回错误码；调度器启动成功后本函数不再返回。
 */
error_code_m App_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_INIT_H */
