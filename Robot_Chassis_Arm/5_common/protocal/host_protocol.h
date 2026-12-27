/*!
 * @file    host_protocol.h
 * @brief   上位机遥控协议编解码：下行命令帧解析与上行位姿反馈帧装配。
 *
 * 帧 ID、帧长、小端字节序、单位换算、量化钳位和 mode 到 HostProtocol_Command_t 的映射
 * 都封装在 host_protocol.c；APP 只传收 CanFrame_t，不接触具体线格式。本模块依赖
 * CAN 帧类型与运动服务的数据类型，不直接用 HAL，也不依赖 RTOS。
 */

#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H

#include "can.h"
#include "error_code.h"
#include "mecanum_types.h"
#include "motion.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 上位机协议命令的类型。
 */
typedef enum {
	HOST_PROTOCOL_COMMAND_STOP = 0,           /*!< 停止命令。 */
	HOST_PROTOCOL_COMMAND_MOVE_TO_POSE = 1,   /*!< 世界系位姿闭环。 */
	HOST_PROTOCOL_COMMAND_HEADING_SPEED = 2,  /*!< 车体平移 + 航向保持。 */
	HOST_PROTOCOL_COMMAND_WORLD_VELOCITY = 3, /*!< 世界系速度。 */
	HOST_PROTOCOL_COMMAND_BODY_VELOCITY = 4   /*!< 车体系速度直通。 */
} HostProtocol_CommandType_m;

/*!
 * @brief 上位机协议解析结果：APP 再把它转换为自己的统一控制命令消息。
 */
typedef struct {
	HostProtocol_CommandType_m type; /*!< 协议命令类型。 */
	union {
		MecanumPose_t pose;               /*!< MOVE_TO_POSE 的目标位姿。 */
		MotionHeadingSpeed_t heading;     /*!< HEADING_SPEED 的平移速度与目标航向。 */
		MecanumVelocity_t world_velocity; /*!< WORLD_VELOCITY 的世界系速度。 */
		MecanumVelocity_t body_velocity;  /*!< BODY_VELOCITY 的车体系速度。 */
	} u;                                  /*!< 按 type 选择的命令参数。 */
} HostProtocol_Command_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 解析一帧上位机下行命令，填充协议命令并输出心跳计数 seq。
 * @param frame 原始 CAN 帧；data 按 mode、seq、A、B、C 的顺序编码，短于协议帧长时视为非法帧。
 * @param command 输出协议命令；解析前整体清零，mode 0 或非法 mode 映射为 STOP。
 * @param seq 输出心跳计数；仅解析成功时写入。
 * @return ERR_NONE 解析成功（包括按 STOP 处理的 mode）；任一指针为空返回 ERR_PARAM；
 *         帧长不足返回 ERR_DATA。失败时不修改 command 和 seq。
 */
error_code_m HostProtocol_Parse_Command(const CanFrame_t *frame, HostProtocol_Command_t *command,
                                        uint8_t *seq);

/*!
 * @brief 把世界系位姿装配成一帧上位机反馈帧。
 * @param pose 待回传的最新位姿；x/y 按 mm、yaw 按 0.01 deg/LSB 四舍五入并钳位到 int16。
 * @param frame 输出 CAN 帧；本函数填写帧 ID、标准帧标志、帧长、保留字节与小端数据。
 * @return ERR_NONE 成功；pose 或 frame 为空返回 ERR_PARAM。
 */
error_code_m HostProtocol_Build_Feedback(const MecanumPose_t *pose, CanFrame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* HOST_PROTOCOL_H */
