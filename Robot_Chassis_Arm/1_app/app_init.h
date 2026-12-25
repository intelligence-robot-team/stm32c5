/**
 ******************************************************************************
 * @file    app_init.h
 * @brief   应用层初始化入口：任务创建与调度器启动。
 ******************************************************************************
 */

#ifndef APP_INIT_H
#define APP_INIT_H

#include "host_link.h"
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化应用层并启动 FreeRTOS 调度器。
 * host：BSP 初始化好的上位机链路设备抽象（封装 Can 对象与接收槽位）。
 * 前提：设备（Board_Init）已初始化完成并填充 device_handles；
 *       Service 由本函数负责初始化。
 * 返回：初始化失败返回错误码；调度器启动成功后不返回。 */
error_code_t App_Init(HostLink *host);

#ifdef __cplusplus
}
#endif

#endif /* APP_INIT_H */
