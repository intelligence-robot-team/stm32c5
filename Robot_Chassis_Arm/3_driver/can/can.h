/**
 ******************************************************************************
 * @file    can.h
 * @brief   CAN 驱动抽象：经典 CAN 帧、订阅槽位、双缓冲/环形缓冲与发送回读。
 *
 * 一个 Can 对象对应一路 FDCAN 控制器（一条 CAN 总线），由 BSP 静态创建并调用
 * 一次 Can_Init；Motor_CAN、CLI 等持有同一个 Can *，通过 Can_Subscribe 在槽位
 * 表里各占一个槽位，再用 Can_Read 从自己的槽位取帧。
 *
 * 中断侧（BSP 的 HAL RX 回调）调用 Can_PushRxFrame，它把 HAL 收到的消息规范化
 * 成 CanFrame 后直接拷贝进匹配槽位的双缓冲/环形缓冲，不延迟到任务。读取侧调用
 * Can_Read 只从缓冲区取已组好的 CanFrame，不做 ZDT 协议解析；ZDT 的功能码、
 * 符号、校验字节和单位换算留在电机子类里。
 ******************************************************************************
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

#define CAN_DATA_MAX       8U  /* 经典 CAN 数据域最大字节数 */
#define CAN_RX_SLOT_MAX    8U  /* 一个 Can 最多同时存在的订阅槽位数 */
#define CAN_RX_RING_DEPTH  8U  /* 环形缓冲模式每个槽位可排队的帧数 */
#define CAN_RX_LEN_ANY     0xFFU /* len_filter 取此值表示不限制长度 */

/* 统一 CAN 帧：目前只支持经典 CAN 数据帧 */
typedef struct
{
    uint32_t id;       /* 标准 ID 右对齐；扩展 ID 为 29 位 */
    uint8_t  extended; /* 0 = 标准 ID，1 = 扩展 ID */
    uint8_t  len;      /* 数据字节数 0..8 */
    uint8_t  data[CAN_DATA_MAX];
} CanFrame;

typedef struct Can Can;

typedef enum
{
    CAN_RX_MODE_DOUBLE = 0, /* 双缓冲：最多保留最新一帧未读 */
    CAN_RX_MODE_RING   = 1, /* 环形缓冲：按到达顺序排队多帧 */
    CAN_RX_MODE_SINGLE = 2, /* 单缓冲：只保留最新一帧，逻辑直接在 can.c 的 if 里 */
} CanRxMode;

/* 槽位的帧存储放在 Can 里，读写逻辑由通用 buffer 模块提供 */
typedef struct
{
    CanFrame      frame;
    volatile bool fresh;
} CanRxSingle;

typedef struct
{
    DoubleBuffer ctrl;
    CanFrame     frame[2];
} CanRxDouble;

typedef struct
{
    RingBuffer ctrl;
    CanFrame   frame[CAN_RX_RING_DEPTH];
} CanRxRing;

typedef struct
{
    uint32_t  id;        /* 过滤匹配值 */
    uint32_t  mask;      /* 参与比较的位；0 = 全收 */
    uint8_t   ext_mode;  /* 0 只收标准帧，1 只收扩展帧，2 两种都收 */
    uint8_t   len_filter; /* 需要的 len；CAN_RX_LEN_ANY = 不限 */
    uint8_t   used;      /* 槽位是否已分配 */
    CanRxMode mode;
    union
    {
        CanRxSingle single;
        CanRxDouble dbl;
        CanRxRing   ring;
    } buf;
} CanRxSlot;

struct Can
{
    hal_fdcan_handle_t *hfdcan; /* BSP 注入的 HAL 句柄 */
    CanRxSlot           rx[CAN_RX_SLOT_MAX];
};

/*
 * 绑定 hfdcan、清空槽位：HAL 状态 IDLE 时启动总线，ACTIVE 则复用。
 * 时钟、引脚、位时序、过滤器、NVIC 由 CubeMX 配置，不在这里做。
 * BSP 对每一路 FDCAN 调一次；之后才能 Can_Subscribe/Can_Write/Can_Read。
 */
error_code_t Can_Init(Can *self, hal_fdcan_handle_t *hfdcan);

/* 写出一帧经典 CAN 数据帧。 */
error_code_t Can_Write(Can *self, const CanFrame *frame);

/*
 * 从自己槽位的缓冲区回读一帧，并消费掉这一帧（清 new_frame_pending / 推进环形 tail）。
 * 没有新帧返回 ERR_NO_DATA；slot 未使用返回 ERR_STATE。
 * 只负责取帧，不做 ZDT 协议解析。
 */
error_code_t Can_Read(Can *self, uint8_t slot, CanFrame *out);

/*
 * 分配一个槽位并登记该槽位的软件过滤条件和缓冲模式。
 * ext_mode: 0 标准帧 / 1 扩展帧 / 2 任意；mask: 0 表示全收。
 * len_filter: 只收该 len 的帧（0..8）；CAN_RX_LEN_ANY = 不限长度。
 * 成功时通过 slot_out 返回槽位号（0..CAN_RX_SLOT_MAX-1）；槽满返回 ERR_STATE。
 * 只能在 Can_Init 成功之后调用；分配过程关中断，防止与接收中断冲突。
 */
error_code_t Can_Subscribe(Can *self, uint32_t id, uint32_t mask,
                          uint8_t ext_mode, uint8_t len_filter,
                          CanRxMode mode, uint8_t *slot_out);

/*
 * 中断侧入口（名字不用 OnRx，避免被当成事件回调注册）：
 * 由 BSP 的 HAL RX 回调每读到一帧就调用，在当前中断上下文里完成组 CanFrame、
 * 槽位过滤，并按各槽位模式直接拷贝进双缓冲或环形缓冲，不向任务延迟。
 * 非匹配帧不写入、不置位；不合法输入（空指针、len > 8、extended > 1）直接忽略。
 */
void Can_PushRxFrame(Can *self, uint32_t id, uint8_t extended,
                     const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* CAN_H */
