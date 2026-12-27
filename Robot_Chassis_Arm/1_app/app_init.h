/*!
 * @file    app_init.h
 * @brief   应用层初始化入口：任务创建与调度器启动。
 */

#ifndef APP_INIT_H
#define APP_INIT_H

#include "host_link.h"
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化应用层并启动 FreeRTOS 调度器。
 * @param host BSP 初始化好的上位机链路设备抽象（封装 Can 对象与接收槽位）。
 * @return 初始化失败返回错误码；调度器启动成功后本函数不再返回。
 *
 * 前提：设备（Board_Init）已初始化完成并填充 device_handles；
 *       Service（ChassisControl / ChassisOdometry / Motion）由本函数负责初始化。
 */
error_code_m App_Init(HostLink_t *host);

#ifdef __cplusplus
}
#endif

#endif /* APP_INIT_H */
