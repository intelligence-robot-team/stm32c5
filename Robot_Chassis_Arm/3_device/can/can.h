/*!
 * @file    can.h
 * @brief   CAN 驱动抽象：经典 CAN 帧收发、订阅槽位与单缓冲/双缓冲/环形缓冲接收。
 *
 * 一个 CAN 对象对应一路 FDCAN 控制器（一条 CAN 总线），由 BSP 静态创建并调用一次 Can_Init；
 * 电机 CAN 基类、CLI 等模块持有同一个 CAN 对象指针，通过 Can_Subscribe 在槽位表里各占一个槽位，
 * 再用 Can_Read 从自己的槽位取帧。
 *
 * 中断侧（BSP 的 HAL RX 回调）调用 Can_Push_Rx_Frame，它把 HAL 收到的消息规范化成 CanFrame_t 后
 * 直接拷贝进匹配槽位的缓冲区，不延迟到任务。读取侧调用 Can_Read 只从缓冲区取已组好的 CanFrame_t，
 * 不做 ZDT 协议解析；ZDT 的功能码、符号、校验字节和单位换算留在电机子类里。
 */

#ifndef CAN_H
#define CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "double_buffer.h"
#include "error_code.h"
#include "ring_buffer.h"
#include "stm32_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 宏定义 =================================================*/
#define CAN_DATA_MAX (8U)      /*!< 经典 CAN 数据域最大字节数。 */
#define CAN_RX_SLOT_MAX (8U)   /*!< 一个 CAN 对象最多同时存在的订阅槽位数。 */
#define CAN_RX_RING_DEPTH (8U) /*!< 环形缓冲模式每个槽位可排队的帧数。 */
#define CAN_RX_LEN_ANY (0xFFU) /*!< len_filter 取此值表示不限制数据长度。 */

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 统一 CAN 帧，目前只支持经典 CAN 数据帧。
 */
typedef struct {
	uint32_t id;                /*!< 标准 ID 右对齐；扩展 ID 为 29 位。 */
	uint8_t extended;           /*!< 0 = 标准 ID，1 = 扩展 ID。 */
	uint8_t len;                /*!< 数据字节数，范围 0..CAN_DATA_MAX。 */
	uint8_t data[CAN_DATA_MAX]; /*!< 数据域，未使用的尾部字节保持 0。 */
} CanFrame_t;

typedef struct Can_t Can_t;

/*!
 * @brief 订阅槽位的接收缓冲模式。
 */
typedef enum {
	CAN_RX_MODE_DOUBLE = 0, /*!< 双缓冲：最多保留最新一帧未读。 */
	CAN_RX_MODE_RING = 1, /*!< 环形缓冲：按到达顺序排队多帧，满后丢弃新帧。 */
	CAN_RX_MODE_SINGLE = 2, /*!< 单缓冲：只保留最新一帧，由本模块直接维护。 */
} CanRxMode_m;

/*!
 * @brief 单缓冲槽位的帧存储与“有新帧”标志。
 */
typedef struct {
	CanFrame_t frame;    /*!< 最近一帧的完整副本。 */
	volatile bool fresh; /*!< 自上次读取后是否收到过新帧，与中断共享。 */
} CanRxSingle_t;

/*!
 * @brief 双缓冲槽位的控制块与两块帧存储。
 */
typedef struct {
	DoubleBuffer_t ctrl; /*!< 通用双缓冲控制块。 */
	CanFrame_t frame[2]; /*!< 读写两个下标各对应一块帧存储。 */
} CanRxDouble_t;

/*!
 * @brief 环形缓冲槽位的控制块与帧队列存储。
 */
typedef struct {
	RingBuffer_t ctrl;                   /*!< 通用环形缓冲控制块。 */
	CanFrame_t frame[CAN_RX_RING_DEPTH]; /*!< 按到达顺序排队的帧存储。 */
} CanRxRing_t;

/*!
 * @brief 订阅槽位：过滤条件、缓冲模式与对应的帧存储。
 */
typedef struct {
	uint32_t id;   /*!< 过滤匹配值，与收到帧的 ID 按位异或后再与 mask 相与。 */
	uint32_t mask; /*!< 参与比较的位；0 表示全部接收。 */
	uint8_t ext_mode;   /*!< 0 只收标准帧，1 只收扩展帧，2 两种都收。 */
	uint8_t len_filter; /*!< 只收该数据长度的帧；CAN_RX_LEN_ANY 表示不限。 */
	uint8_t used;       /*!< 槽位是否已分配。 */
	CanRxMode_m mode;   /*!< 该槽位使用的缓冲模式。 */
	union {
		CanRxSingle_t single; /*!< 单缓冲模式存储。 */
		CanRxDouble_t dbl;    /*!< 双缓冲模式存储。 */
		CanRxRing_t ring;     /*!< 环形缓冲模式存储。 */
	} buf;                    /*!< 按 mode 选用的帧存储。 */
} CanRxSlot_t;

/*!
 * @brief CAN 设备抽象对象，保存 HAL 句柄与所有订阅槽位。
 */
struct Can_t {
	hal_fdcan_handle_t *hfdcan; /*!< BSP 注入的 HAL FDCAN 句柄，Can_Init 成功前为空。 */
	CanRxSlot_t rx[CAN_RX_SLOT_MAX]; /*!< 订阅槽位表，下标即 Can_Read 使用的槽位号。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 绑定 HAL 句柄并清空槽位表；总线处于 IDLE 时启动，已 ACTIVE 时直接复用。
 *
 * 时钟、引脚、位时序、过滤器、NVIC 由 CubeMX 配置，不在这里做。
 * BSP 对每一路 FDCAN 调用一次；之后才能 Can_Subscribe/Can_Write/Can_Read。
 * @param self CAN 对象。
 * @param hfdcan BSP 提供的 HAL FDCAN 句柄。
 * @return ERR_NONE 成功；参数为空返回 ERR_PARAM；HAL 状态既非 IDLE 也非 ACTIVE 返回 ERR_STATE；
 *         启动总线失败返回 ERR_FAIL。
 */
error_code_m Can_Init(Can_t *self, hal_fdcan_handle_t *hfdcan);

/*!
 * @brief 发送一帧经典 CAN 数据帧。
 * @param self CAN 对象。
 * @param frame 待发送的帧：ID、标准/扩展格式、数据长度与数据域。
 * @return ERR_NONE 成功；参数为空、ID 超出所选格式范围或长度非法返回 ERR_PARAM；
 *         总线未初始化返回 ERR_STATE；HAL 提交发送失败返回 ERR_FAIL。
 */
error_code_m Can_Write(Can_t *self, const CanFrame_t *frame);

/*!
 * @brief 从自己的槽位取出一帧并消费掉该帧（单缓冲清 fresh，双缓冲交换下标，环形缓冲推进 tail）。
 *
 * 只负责取帧，不做 ZDT 协议解析。
 * @param self CAN 对象。
 * @param slot Can_Subscribe 返回的槽位号。
 * @param out 输出取到的帧。
 * @return ERR_NONE 成功；参数为空或槽位号越界返回 ERR_PARAM；槽位未分配或缓冲模式未知返回 ERR_STATE；
 *         没有新帧返回 ERR_NO_DATA。
 */
error_code_m Can_Read(Can_t *self, uint8_t slot, CanFrame_t *out);

/*!
 * @brief 分配一个槽位并登记该槽位的软件过滤条件与缓冲模式。
 *
 * 只能在 Can_Init 成功之后调用；分配过程关中断，防止与接收中断冲突。
 * @param self CAN 对象。
 * @param id 过滤匹配值。
 * @param mask 参与比较的位，0 表示全部接收。
 * @param ext_mode 0 只收标准帧 / 1 只收扩展帧 / 2 两种都收。
 * @param len_filter 只收该数据长度的帧（0..CAN_DATA_MAX）；CAN_RX_LEN_ANY 表示不限长度。
 * @param mode 该槽位的缓冲模式。
 * @param slot_out 输出分配到的槽位号（0..CAN_RX_SLOT_MAX-1）。
 * @return ERR_NONE 成功；参数为空或非法返回 ERR_PARAM；总线未初始化或槽位已满返回 ERR_STATE。
 */
error_code_m Can_Subscribe(Can_t *self, uint32_t id, uint32_t mask, uint8_t ext_mode,
                           uint8_t len_filter, CanRxMode_m mode, uint8_t *slot_out);

/*!
 * @brief 中断侧入口：把 HAL 收到的一帧按过滤条件分发到匹配槽位的缓冲区。
 *
 * 由 BSP 的 HAL RX 回调每读到一帧就调用，在当前中断上下文里完成组帧、槽位过滤，
 * 并按各槽位模式直接拷贝进单缓冲、双缓冲或环形缓冲，不向任务延迟。
 * 不匹配的槽位不写入；非法输入直接忽略。
 * @param self CAN 对象。
 * @param id 收到帧的 ID（标准 ID 右对齐）。
 * @param extended 0 = 标准帧，1 = 扩展帧；其它值忽略本帧。
 * @param data 数据域起始地址，len 为 0 时可为空。
 * @param len 数据字节数，大于 CAN_DATA_MAX 时忽略本帧。
 * @return None。
 */
void Can_Push_Rx_Frame(Can_t *self, uint32_t id, uint8_t extended, const uint8_t *data,
                       uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* CAN_H */
