/**
 ******************************************************************************
 * @file    remote_cmd.h
 * @brief   上位机遥控命令逻辑 DTO（协议参考）：物理链路（CAN1 / CAN FD 或串口）解析后填入。
 *          原 command_task 已移除，通讯改由队友的 CLI 方案负责，当前没有消费者。
 *
 * 物理帧格式（ID、字节打包）依赖 Q-1 / Q-4，尚未固定；这里只定义逻辑字段与
 * 缩放常数（对应 上位机遥控协议.md 第 3 节“建议载荷”）。
 ******************************************************************************
 */

#ifndef REMOTE_CMD_H
#define REMOTE_CMD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    REMOTE_MODE_STOP           = 0, /* 停车/急停 */
    REMOTE_MODE_MOVE_TO_POSE   = 1, /* A=x(mm)  B=y(mm)      C=yaw(0.1°) */
    REMOTE_MODE_HEADING_SPEED  = 2, /* A=vx(mm/s) B=vy(mm/s) C=heading(0.1°) */
    REMOTE_MODE_WORLD_VELOCITY = 3, /* A=vx(mm/s) B=vy(mm/s) C=wz(0.001 rad/s) */
    REMOTE_MODE_BODY_VELOCITY  = 4  /* A=vx(mm/s) B=vy(mm/s) C=wz(0.001 rad/s) */
} RemoteMode_t;

typedef struct
{
    uint8_t mode; /* RemoteMode_t，非法值由消费者丢弃 */
    uint8_t seq;  /* 滚动序号 0~255 */
    int16_t a;    /* 随 mode 解释的原始整数 */
    int16_t b;
    int16_t c;
} RemoteCmdDto_t;

/* 逻辑字段缩放（建议载荷） */
#define REMOTE_YAW_DEG_PER_LSB  0.1f   /* mode 1/2 的 C：0.1°/LSB */
#define REMOTE_WZ_RAD_S_PER_LSB 0.001f /* mode 3/4 的 C：0.001 rad/s/LSB */

#ifdef __cplusplus
}
#endif

#endif /* REMOTE_CMD_H */
