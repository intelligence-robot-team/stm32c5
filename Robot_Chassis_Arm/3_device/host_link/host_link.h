/*!
 * @file    host_link.h
 * @brief   上位机通信链路设备抽象基类：定义链路统一的读写接口。
 *
 * 分工：
 *   - 上层（APP）直接使用 3_device/device_handles.h 的 g_host_link，经
 *     HostLink_Read()/HostLink_Write() 收发 CanFrame_t，不需要知道链路的具体实现
 *     （如 Can 句柄、槽位号），也不通过 App_Init/CommandTask_Init 重复传入句柄。
 *   - 基类只保存 HostLinkOps_t 接口表，不持有 Can 句柄或接收槽位。
 *   - BSP 负责创建并初始化具体子类（当前为 HostLink_CAN_Init），再把基类
 *     指针填入 device_handles 的 g_host_link。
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

/*================================================= 类型定义 =================================================*/
struct HostLink; /* 前向声明，供 HostLinkOps_t 的回调签名使用。 */

/*!
 * @brief 上位机链路操作接口表：由具体子类绑定到基类。
 */
typedef struct {
	error_code_m (*Read)(struct HostLink *self, CanFrame_t *frame);        /*!< 读一帧。 */
	error_code_m (*Write)(struct HostLink *self, const CanFrame_t *frame); /*!< 写一帧。 */
} HostLinkOps_t;

/*!
 * @brief 上位机链路基类：只保存接口表。
 */
typedef struct HostLink {
	const HostLinkOps_t *ops; /*!< 唯一接口表，由具体子类 Init 绑定。 */
} HostLink_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 清空 ops；由子类 Init 按名字调用，不进入 HostLinkOps_t 表。
 * @param self 链路基类对象。
 * @return ERR_NONE 成功；self 为空返回 ERR_PARAM。
 */
error_code_m HostLink_Init(struct HostLink *self);

/*!
 * @brief 对外统一读接口：判空并转发到基类 Ops 表。
 * @param self 链路基类对象。
 * @param frame 输出取到的帧。
 * @return ERR_NONE 成功；任一参数为空返回 ERR_PARAM；未绑定 ops 返回 ERR_STATE；
 *         其余错误码由具体子类返回。
 */
error_code_m HostLink_Read(struct HostLink *self, CanFrame_t *frame);

/*!
 * @brief 对外统一写接口：判空并转发到基类 Ops 表。
 * @param self 链路基类对象。
 * @param frame 待发送的帧。
 * @return ERR_NONE 成功；任一参数为空返回 ERR_PARAM；未绑定 ops 返回 ERR_STATE；
 *         其余错误码由具体子类返回。
 */
error_code_m HostLink_Write(struct HostLink *self, const CanFrame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* HOST_LINK_H */
