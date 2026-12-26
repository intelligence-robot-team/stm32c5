/*!
 * @file    remote_cmd.h
 * @brief   上位机遥控命令逻辑 DTO：物理链路（CAN1 / CAN FD 或串口）解析后放入环形缓冲区。
 *          command_task 通过 RemoteCmdSource_Pop() 取出一条指令并分发。
 *
 * 物理帧格式（ID、字节打包）依赖 Q-1 / Q-4，尚未固定；这里只定义逻辑字段与
 * 缩放常数（对应 上位机遥控协议.md 第 3 节“建议载荷”）。
 *
 * seq 同时是通信心跳计数：树莓派每发送一条消息（包括重复下发的命令）必须把它加一
 * （uint8 自然回绕）。command_task 只在 seq 相对上一条已处理消息发生变化时认定
 * 收到新消息并刷新本地心跳计时；seq 相同的重复消息不续命。
 */

#ifndef REMOTE_CMD_H
#define REMOTE_CMD_H

#include <stdbool.h>
#include <stdint.h>
#include "chassis_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 上位机遥控模式，对应消息中的 mode 字段。
 */
typedef enum {
	REMOTE_MODE_STOP = 0,           /*!< 停车/急停。 */
	REMOTE_MODE_MOVE_TO_POSE = 1,   /*!< A=x(mm) B=y(mm) C=yaw(0.1°)。 */
	REMOTE_MODE_HEADING_SPEED = 2,  /*!< A=vx(mm/s) B=vy(mm/s) C=heading(0.1°)。 */
	REMOTE_MODE_WORLD_VELOCITY = 3, /*!< A=vx(mm/s) B=vy(mm/s) C=wz(0.001 rad/s)。 */
	REMOTE_MODE_BODY_VELOCITY = 4   /*!< A=vx(mm/s) B=vy(mm/s) C=wz(0.001 rad/s)。 */
} RemoteMode_m;

/*!
 * @brief 上位机遥控命令的逻辑字段，与物理帧格式无关。
 */
typedef struct {
	uint8_t mode; /*!< RemoteMode_m，非法值由消费者丢弃。 */
	uint8_t seq;  /*!< 心跳计数：每条发送的消息递增（0~255 回绕）。 */
	int16_t a;    /*!< 随 mode 解释的原始整数 A。 */
	int16_t b;    /*!< 随 mode 解释的原始整数 B。 */
	int16_t c;    /*!< 随 mode 解释的原始整数 C。 */
} RemoteCmdDto_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 从通讯侧的遥控指令环形缓冲区取出一条待处理消息。
 *        该接口由环形缓冲区实现方提供；remote_cmd.c 中的弱符号空实现仅用于当前可编译、
 *        未接入时保持安全停机，接入后同名强符号会覆盖它。
 * @param out_cmd 输出一条完整的遥控命令。
 * @return true：out_cmd 已写入一条完整消息；false：当前没有新消息。
 */
bool RemoteCmdSource_Pop(RemoteCmdDto_t *out_cmd);

/*!
 * @brief 向上位机回传当前控制/里程计快照。
 *        该接口由通讯层实现；remote_cmd.c 中的弱符号空实现供尚未接入时编译链接。
 * @param feedback 待回传的遥测快照。
 * @return None
 */
void RemoteFeedback_Send(const Chassis_Feedback_t *feedback);

/* 逻辑字段缩放（建议载荷） */
#define REMOTE_YAW_DEG_PER_LSB (0.1f)    /*!< mode 1/2 的 C：0.1°/LSB。 */
#define REMOTE_WZ_RAD_S_PER_LSB (0.001f) /*!< mode 3/4 的 C：0.001 rad/s/LSB。 */

#ifdef __cplusplus
}
#endif

#endif /* REMOTE_CMD_H */
