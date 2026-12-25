/**
 ******************************************************************************
 * @file    host_link.h
 * @brief   上位机通信链路设备抽象基类：定义链路统一的读写接口。
 *
 * 分工：
 *   - 上层（APP）只持有 HostLink *（经 3_device/device_handles.h 的 g_host_link
 *     或由 App_Init 参数注入），经 HostLink_Read()/HostLink_Write() 收发
 *     CanFrame，不需要知道链路的具体实现（如 Can 句柄、槽位号）。
 *   - 基类只保存 HostLinkOps 接口表，不持有 Can 句柄或接收槽位。
 *   - BSP 负责创建并初始化具体子类（当前为 HostLink_CAN_Init），再把基类
 *     指针交给上层。
 ******************************************************************************
 */

#ifndef HOST_LINK_H
#define HOST_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "can.h"
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct HostLink HostLink;

typedef struct
{
    error_code_t (*Read)(HostLink *self, CanFrame *frame);
    error_code_t (*Write)(HostLink *self, const CanFrame *frame);
} HostLinkOps;

struct HostLink
{
    const HostLinkOps *ops; /* 唯一接口表，由具体子类 Init 绑定 */
};

/* 独立初始化函数：清空 ops，不进入 HostLinkOps 表；由子类 Init 按名字调用。 */
error_code_t HostLink_Init(HostLink *self);

/* 对外统一接口：判空并转发到基类 Ops 表。 */
error_code_t HostLink_Read(HostLink *self, CanFrame *frame);
error_code_t HostLink_Write(HostLink *self, const CanFrame *frame);

#ifdef __cplusplus
}
#endif

#endif /* HOST_LINK_H */
