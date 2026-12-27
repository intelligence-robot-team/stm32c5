/*!
 * @file    host_protocol.c
 * @brief   上位机遥控协议编解码实现：解析下行命令帧、装配上行位姿反馈帧。
 */

#include "host_protocol.h"
#include <stddef.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
/* 上行反馈帧（暂定，Q-4 物理协议确定后可调整）：标准帧 ID 0x101，8 字节小端：
 *   [0..1] x_mm (int16)   [2..3] y_mm (int16)
 *   [4..5] yaw (0.01°, int16)   [6..7] 保留 0 */
#define HOST_PROTOCOL_FEEDBACK_CAN_ID (0x101U)          /*!< 上行反馈帧的 CAN ID。 */
#define HOST_PROTOCOL_FEEDBACK_YAW_LSB_PER_DEG (100.0f) /*!< 上行帧 yaw 的编码系数，100 LSB/deg。 */

/* 下行命令帧（暂定，Q-1 / Q-4 物理协议确定后可调整）：8 字节小端
 *   [0] mode  [1] seq  [2..3] A  [4..5] B  [6..7] C
 * mode 1/2/3/4 分别解析为统一控制命令，mode 0 或非法 mode 按安全侧映射为 STOP。 */
#define HOST_PROTOCOL_REMOTE_YAW_DEG_PER_LSB (0.1f)    /*!< mode 1/2 的 C：0.1 deg/LSB。 */
#define HOST_PROTOCOL_REMOTE_WZ_RAD_S_PER_LSB (0.001f) /*!< mode 3/4 的 C：0.001 rad/s/LSB。 */

#define HOST_PROTOCOL_COMMAND_FRAME_LEN (8U)  /*!< 下行命令帧长度，单位 byte。 */
#define HOST_PROTOCOL_FEEDBACK_FRAME_LEN (8U) /*!< 上行反馈帧长度，单位 byte。 */
#define HOST_PROTOCOL_I16_MAX (32767.0f)      /*!< int16 上限，用于量化钳位。 */
#define HOST_PROTOCOL_I16_MIN (-32768.0f)     /*!< int16 下限，用于量化钳位。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 把浮点值四舍五入并钳位到 int16 范围。
 */
static int16_t host_protocol_quantize_i16(float value) {
	/* 1：先钳位到 int16 可表示范围 */
	if (value > HOST_PROTOCOL_I16_MAX) {
		value = HOST_PROTOCOL_I16_MAX;
	} else if (value < HOST_PROTOCOL_I16_MIN) {
		value = HOST_PROTOCOL_I16_MIN;
	}

	/* 2：按四舍五入取整 */
	return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验参数与帧长后按小端拆出 mode、seq 与三个 int16，再按 mode 填充协议命令。
 */
error_code_m HostProtocol_Parse_Command(const CanFrame_t *frame, HostProtocol_Command_t *command,
                                        uint8_t *seq) {
	uint8_t mode;
	int16_t a;
	int16_t b;
	int16_t c;

	/* 1：判空并检查帧长 */
	if ((frame == NULL) || (command == NULL) || (seq == NULL)) {
		return ERR_PARAM;
	}
	if (frame->len < HOST_PROTOCOL_COMMAND_FRAME_LEN) {
		return ERR_DATA;
	}

	/* 2：按小端拆出 mode、seq 与三个 int16 参数 */
	mode = frame->data[0];
	*seq = frame->data[1];
	a = (int16_t)((uint16_t)frame->data[2] | ((uint16_t)frame->data[3] << 8));
	b = (int16_t)((uint16_t)frame->data[4] | ((uint16_t)frame->data[5] << 8));
	c = (int16_t)((uint16_t)frame->data[6] | ((uint16_t)frame->data[7] << 8));

	/* 3：先整体清零，再按 mode 填充；非法 mode 按安全侧映射为 STOP */
	memset(command, 0, sizeof(*command));
	switch (mode) {
	case 1U:
		command->type = HOST_PROTOCOL_COMMAND_MOVE_TO_POSE;
		command->u.pose.x_mm = (float)a;
		command->u.pose.y_mm = (float)b;
		command->u.pose.yaw_deg = (float)c * HOST_PROTOCOL_REMOTE_YAW_DEG_PER_LSB;
		break;

	case 2U:
		command->type = HOST_PROTOCOL_COMMAND_HEADING_SPEED;
		command->u.heading.vx_mm_s = (float)a;
		command->u.heading.vy_mm_s = (float)b;
		command->u.heading.heading_deg = (float)c * HOST_PROTOCOL_REMOTE_YAW_DEG_PER_LSB;
		break;

	case 3U:
		command->type = HOST_PROTOCOL_COMMAND_WORLD_VELOCITY;
		command->u.world_velocity.vx_mm_s = (float)a;
		command->u.world_velocity.vy_mm_s = (float)b;
		command->u.world_velocity.wz_rad_s = (float)c * HOST_PROTOCOL_REMOTE_WZ_RAD_S_PER_LSB;
		break;

	case 4U:
		command->type = HOST_PROTOCOL_COMMAND_BODY_VELOCITY;
		command->u.body_velocity.vx_mm_s = (float)a;
		command->u.body_velocity.vy_mm_s = (float)b;
		command->u.body_velocity.wz_rad_s = (float)c * HOST_PROTOCOL_REMOTE_WZ_RAD_S_PER_LSB;
		break;

	case 0U:
	default:
		command->type = HOST_PROTOCOL_COMMAND_STOP;
		break;
	}
	return ERR_NONE;
}

/*!
 * @brief 量化位姿的三个分量，再按小端装配上行反馈帧。
 */
error_code_m HostProtocol_Build_Feedback(const MecanumPose_t *pose, CanFrame_t *frame) {
	int16_t x_mm;
	int16_t y_mm;
	int16_t yaw;

	/* 1：判空 */
	if ((pose == NULL) || (frame == NULL)) {
		return ERR_PARAM;
	}

	/* 2：用量化后的 int16 表示 x/y/yaw */
	x_mm = host_protocol_quantize_i16(pose->x_mm);
	y_mm = host_protocol_quantize_i16(pose->y_mm);
	yaw = host_protocol_quantize_i16(pose->yaw_deg * HOST_PROTOCOL_FEEDBACK_YAW_LSB_PER_DEG);

	/* 3：按小端装配 8 字节帧，保留字节保持 0 */
	frame->id = HOST_PROTOCOL_FEEDBACK_CAN_ID;
	frame->extended = 0U;
	frame->len = HOST_PROTOCOL_FEEDBACK_FRAME_LEN;
	memset(frame->data, 0, sizeof(frame->data));
	frame->data[0] = (uint8_t)((uint16_t)x_mm & 0xFFU);
	frame->data[1] = (uint8_t)(((uint16_t)x_mm >> 8) & 0xFFU);
	frame->data[2] = (uint8_t)((uint16_t)y_mm & 0xFFU);
	frame->data[3] = (uint8_t)(((uint16_t)y_mm >> 8) & 0xFFU);
	frame->data[4] = (uint8_t)((uint16_t)yaw & 0xFFU);
	frame->data[5] = (uint8_t)(((uint16_t)yaw >> 8) & 0xFFU);
	return ERR_NONE;
}
