/*!
 * @file    motor_stepper_zdt_emm.c
 * @brief   张大头 X42 Emm_V5.0 固件协议实现（CAN 经典帧，扩展帧 ID）。
 *
 * 串口自由协议帧：Addr | 功能码 | 数据 ... | 0x6B（多字节大端）。
 * CAN 封装：扩展帧 ID = (Addr << 8) | 包序号，数据域去掉首字节 Addr。
 * 发送时叶子直接组 CanFrame_t 调 Can_Write；接收用 Can_Read 从自己的槽位取 CanFrame_t，
 * 本文件读时做 ZDT 的 0x36/符号/0x6B 校验，并完成连续计数与增量换算。
 */

#include "motor_stepper_zdt_emm.h"
#include "container_of.h"
#include <math.h>

/*================================================= 宏定义 =================================================*/
#define ZDT_EMM_FUNC_SPEED (0xF6U)
#define ZDT_EMM_FUNC_READ_POS (0x36U)
#define ZDT_EMM_CHECKSUM (0x6BU)
#define ZDT_EMM_POS_FRAME_LEN (7U) /*!< 36 | SIGN | POS[4] | 6B */
#define ZDT_EMM_SPEED_FRAME_LEN (7U)
#define ZDT_EMM_QUERY_FRAME_LEN (2U)
#define ZDT_EMM_SIGN_NEGATIVE (0x01U)
#define ZDT_EMM_SIGN_MAX (0x01U)
#define ZDT_EMM_DIR_CCW (0x01U)
#define ZDT_EMM_DIR_CW (0x00U)
#define ZDT_EMM_SYNC_IMMEDIATE (0x00U)
#define ZDT_EMM_NODE_ID_SHIFT (8U)
#define ZDT_EMM_EXTENDED_FRAME (1U)
#define ZDT_EMM_BYTE_MASK (0xFFU)

#define ZDT_EMM_MAX_RPM (3000.0f)
#define ZDT_EMM_RAW_MAX_1RPM (INT32_C(3000))
#define ZDT_EMM_RAW_MAX_0P1RPM (INT32_C(30000))
#define ZDT_EMM_RAW_SCALE_1RPM (1.0f)
#define ZDT_EMM_RAW_SCALE_0P1RPM (10.0f)
#define ZDT_EMM_COUNTS_PER_REV (65536.0f)

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 解析出新的 0x36 位置计数后，按 32 位补码编码更新连续位置与增量。
 */
static bool emm_update_position_code(Motor_t *self, uint32_t raw_code) {
	/* 1：检查输入指针 */
	if (self == NULL) {
		return false;
	}

	/* 2：区分首次建基线与后续帧 */
	if (!self->have_raw) {
		/* 首次有效帧：以驱动器当前计数建立连续累计基线，本帧增量为 0 */
		self->total_counts = (int64_t)(int32_t)raw_code;
		self->last_raw_code = raw_code;
		self->have_raw = true;
		self->delta_rev = 0.0f;
	} else {
		/* 无符号模 2^32 差值：跨零、驱动器计数回绕自动吸收；
         * 只要单次真实增量绝对值 < 2^31 count，结果就是正确增量。 */
		int32_t delta_counts = (int32_t)(uint32_t)(raw_code - self->last_raw_code);

		self->total_counts += (int64_t)delta_counts;
		self->last_raw_code = raw_code;
		self->delta_rev = (float)delta_counts / ZDT_EMM_COUNTS_PER_REV;
	}

	/* 3：刷新连续位置和有效标志 */
	self->position_rev = (float)self->total_counts / ZDT_EMM_COUNTS_PER_REV;
	self->position_valid = true;
	return true;
}

/*!
 * @brief 把统一 RPM 目标换算为 Emm 协议速度帧并发送。
 */
static error_code_m emm_set_speed(Motor_t *motor, float speed_rpm) {
	Motor_StepperZDT_Emm_t *self;
	uint8_t dir;
	CanFrame_t frame;
	float magnitude;
	float scale;
	int32_t raw;
	int32_t raw_max;
	uint16_t raw_u16;

	/* 1：检查输入并限制在协议允许的转速范围内 */
	if (motor == NULL) {
		return ERR_PARAM;
	}
	self = container_of(motor, Motor_StepperZDT_Emm_t, base.base);

	if (isnan(speed_rpm)) {
		return ERR_PARAM;
	}
	if (speed_rpm > ZDT_EMM_MAX_RPM) {
		speed_rpm = ZDT_EMM_MAX_RPM;
	} else if (speed_rpm < -ZDT_EMM_MAX_RPM) {
		speed_rpm = -ZDT_EMM_MAX_RPM;
	}

	/* 2：拆分方向与幅值 */
	if (speed_rpm < 0.0f) {
		dir = ZDT_EMM_DIR_CCW;
		magnitude = -speed_rpm;
	} else {
		dir = ZDT_EMM_DIR_CW;
		magnitude = speed_rpm;
	}

	/* 3：按 S_Vel_IS 把 RPM 换算为协议计数并做范围保护 */
	scale = self->config.s_vel_is_enable ? ZDT_EMM_RAW_SCALE_0P1RPM : ZDT_EMM_RAW_SCALE_1RPM;
	raw_max = self->config.s_vel_is_enable ? ZDT_EMM_RAW_MAX_0P1RPM : ZDT_EMM_RAW_MAX_1RPM;
	raw = (int32_t)lroundf(magnitude * scale);
	if (raw < 0) {
		raw = 0;
	}
	if (raw > raw_max) {
		raw = raw_max;
	}

	/* 4：组帧：F6 | DIR | VEL_H | VEL_L | ACC | SYNC | 6B */
	raw_u16 = (uint16_t)raw;
	frame.id = (uint32_t)self->base.node_id << ZDT_EMM_NODE_ID_SHIFT;
	frame.extended = ZDT_EMM_EXTENDED_FRAME;
	frame.len = ZDT_EMM_SPEED_FRAME_LEN;
	frame.data[0] = ZDT_EMM_FUNC_SPEED;
	frame.data[1] = dir;
	frame.data[2] = (uint8_t)((raw_u16 >> 8) & ZDT_EMM_BYTE_MASK);
	frame.data[3] = (uint8_t)(raw_u16 & ZDT_EMM_BYTE_MASK);
	frame.data[4] = self->config.acc_gear;
	frame.data[5] = ZDT_EMM_SYNC_IMMEDIATE;
	frame.data[6] = ZDT_EMM_CHECKSUM;

	/* 5：发送到共享 Can，错误码原样返回 */
	return Can_Write(self->base.can, &frame);
}

/*!
 * @brief 发送只包含功能码与校验字节的位置查询帧。
 */
static error_code_m emm_request_position(Motor_t *motor) {
	Motor_StepperZDT_Emm_t *self;
	CanFrame_t frame;

	/* 1：检查输入并恢复完整子类对象地址 */
	if (motor == NULL) {
		return ERR_PARAM;
	}
	self = container_of(motor, Motor_StepperZDT_Emm_t, base.base);

	/* 2：只发送 0x36 查询，不等待应答；应答由 Can 槽位接收，读取时再解析 */
	frame.id = (uint32_t)self->base.node_id << ZDT_EMM_NODE_ID_SHIFT;
	frame.extended = ZDT_EMM_EXTENDED_FRAME;
	frame.len = ZDT_EMM_QUERY_FRAME_LEN;
	frame.data[0] = ZDT_EMM_FUNC_READ_POS;
	frame.data[1] = ZDT_EMM_CHECKSUM;

	/* 3：发送查询帧 */
	return Can_Write(self->base.can, &frame);
}

/*!
 * @brief 校验 CAN 应答帧字段，并把数据域解析为 32 位补码计数编码。
 */
static bool emm_decode_raw_code(const CanFrame_t *frame, uint32_t *raw_code) {
	uint32_t mag;

	/* 1：检查指针与协议字段（长度、功能码、符号位、校验字节） */
	if ((frame == NULL) || (raw_code == NULL) || (frame->len != ZDT_EMM_POS_FRAME_LEN) ||
	    (frame->data[0] != ZDT_EMM_FUNC_READ_POS) || (frame->data[1] > ZDT_EMM_SIGN_MAX) ||
	    (frame->data[6] != ZDT_EMM_CHECKSUM)) {
		return false;
	}

	/* 2：把 4 字节大端幅值拼成 uint32_t */
	mag = ((uint32_t)frame->data[2] << 24) | ((uint32_t)frame->data[3] << 16) |
	      ((uint32_t)frame->data[4] << 8) | ((uint32_t)frame->data[5]);

	/* 3：符号 + 幅值 → 模 2^32 补码编码（负数取 0 - mag） */
	*raw_code = (frame->data[1] == ZDT_EMM_SIGN_NEGATIVE) ? (uint32_t)(0U - mag) : mag;
	return true;
}

/*!
 * @brief 读取本叶子的位置应答并更新连续位置/增量。
 */
static error_code_m emm_take_position(Motor_t *motor) {
	Motor_StepperZDT_Emm_t *self;
	CanFrame_t frame;
	error_code_m ret;
	uint32_t raw_code;

	/* 1：检查输入、恢复完整对象地址并清空本次增量 */
	if (motor == NULL) {
		return ERR_PARAM;
	}
	self = container_of(motor, Motor_StepperZDT_Emm_t, base.base);
	motor->delta_rev = 0.0f;

	/* 2：从本节点的 Can 槽位读取原始帧 */
	ret = Can_Read(self->base.can, self->base.rx_slot, &frame);
	if (ret == ERR_NO_DATA) {
		return ERR_NONE;
	}
	if (ret != ERR_NONE) {
		return ret;
	}

	/* 3：校验协议字段并更新连续位置/增量 */
	if (!emm_decode_raw_code(&frame, &raw_code)) {
		return ERR_DATA;
	}
	if (!emm_update_position_code(motor, raw_code)) {
		return ERR_DATA;
	}
	return ERR_NONE;
}

/*!
 * @brief 读取 Emm 连续累计位置。
 */
static error_code_m emm_read_position(Motor_t *motor, float *position_rev) {
	error_code_m err;

	/* 1：检查输入参数 */
	if ((motor == NULL) || (position_rev == NULL)) {
		return ERR_PARAM;
	}

	/* 2：取出新帧并更新缓存 */
	err = emm_take_position(motor);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：从未有有效帧时返回 ERR_NO_DATA，否则输出连续位置 */
	if (!motor->position_valid) {
		return ERR_NO_DATA;
	}
	*position_rev = motor->position_rev;
	return ERR_NONE;
}

/*!
 * @brief 读取 Emm 本次位置增量。
 */
static error_code_m emm_read_delta(Motor_t *motor, float *delta_rev) {
	error_code_m err;

	/* 1：检查输入参数 */
	if ((motor == NULL) || (delta_rev == NULL)) {
		return ERR_PARAM;
	}

	/* 2：取出新帧并更新缓存 */
	err = emm_take_position(motor);
	if (err != ERR_NONE) {
		return err;
	}

	/* 3：从未有有效帧时返回 ERR_NO_DATA，否则输出本次增量 */
	if (!motor->position_valid) {
		return ERR_NO_DATA;
	}
	*delta_rev = motor->delta_rev;
	return ERR_NONE;
}

/*================================================= 内部静态变量 =================================================*/
/*!
 * @brief Emm 子类的运行期接口表。
 */
static const MotorOps_t s_emm_ops = {
    .Set_Speed = emm_set_speed,
    .Request_Position = emm_request_position,
    .Read_Position = emm_read_position,
    .Read_Delta = emm_read_delta,
};

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 初始化 Emm 协议电机对象，绑定 Ops 并保存配置。
 */
error_code_m Motor_StepperZDT_Emm_Init(Motor_StepperZDT_Emm_t *self, Can_t *can, uint8_t node_id,
                                       const Motor_StepperZDT_EmmConfig_t *config) {
	error_code_m ret;

	/* 1：检查输入参数 */
	if ((self == NULL) || (can == NULL) || (config == NULL) || (node_id == 0U)) {
		return ERR_PARAM;
	}

	/* 2：初始化 CAN 电机中间基类（Motor_Init + Can_Subscribe） */
	ret = Motor_CAN_Init(&self->base, can, node_id);
	if (ret != ERR_NONE) {
		return ret;
	}

	/* 3：保存配置并绑定 Emm 子类 Ops 表 */
	self->config = *config;
	self->base.base.ops = &s_emm_ops;
	return ERR_NONE;
}
