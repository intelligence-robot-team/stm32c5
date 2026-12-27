/*!
 * @file    imu_atk.c
 * @brief   正点原子 ATK 惯性模块子类实现：DMA+IDLE 接收、通用双缓冲、读时解析与置偏。
 *
 * 协议帧：55 55 | TYPE | LEN | DATA... | SUM，整帧长度 = LEN + 5，SUM 为前面所有字节之和的低 8 位。
 * 接收 TYPE=0x01、LEN=6 的姿态角帧，以及 TYPE=0x03、LEN=12 的加速度 + 角速度帧。
 * 数据区均为小端 int16：姿态角按 roll/pitch/yaw；加速度 + 角速度按 Ax/Ay/Az/Gx/Gy/Gz。
 * 中断侧只做拆帧与格式校验，把整帧压入对应通用双缓冲；任务侧在读取接口中才解析并缓存。
 * 姿态角叠加置偏；角速度和加速度不做置偏。
 */

#include "imu_atk.h"
#include "math_utils.h"

/*================================================= 宏定义 =================================================*/
#define IMU_ATK_HEADER_0 (0x55U)             /*!< 帧头第 1 字节。 */
#define IMU_ATK_HEADER_1 (0x55U)             /*!< 帧头第 2 字节。 */
#define IMU_ATK_TYPE_ANGLE (0x01U)           /*!< 姿态角帧类型。 */
#define IMU_ATK_ANGLE_LEN (6U)               /*!< 姿态角帧数据区字节数：3 轴 × int16。 */
#define IMU_ATK_TYPE_ACCEL_GYRO (0x03U)      /*!< 加速度 + 角速度帧类型。 */
#define IMU_ATK_ACCEL_GYRO_LEN (12U)         /*!< 加速度 + 角速度帧数据区字节数：6 轴 × int16。 */
#define IMU_ATK_MAX_DATA_LEN (12U)           /*!< 数据区长度合法上限，超过视为残帧。 */
#define IMU_ATK_FRAME_OVERHEAD (5U)          /*!< 帧头 2 字节 + TYPE + LEN + SUM。 */
#define IMU_ATK_TYPE_INDEX (2U)              /*!< TYPE 在帧中的下标。 */
#define IMU_ATK_LEN_INDEX (3U)               /*!< LEN 在帧中的下标。 */
#define IMU_ATK_PAYLOAD_INDEX (4U)           /*!< 数据区起始下标。 */
#define IMU_ATK_FULL_SCALE_COUNTS (32768.0f) /*!< int16 满量程对应的计数。 */
#define IMU_ATK_DEG_PER_COUNT (180.0f / IMU_ATK_FULL_SCALE_COUNTS) /*!< 角度换算系数。 */
#define IMU_ATK_GYRO_FULL_SCALE_DPS (2000.0f) /*!< 陀螺仪默认量程：±2000 deg/s。 */
#define IMU_ATK_ACCEL_FULL_SCALE_G (16.0f)    /*!< 加速度计默认量程：±16 g。 */
#define IMU_ATK_GYRO_DPS_PER_COUNT (IMU_ATK_GYRO_FULL_SCALE_DPS / IMU_ATK_FULL_SCALE_COUNTS)
#define IMU_ATK_ACCEL_G_PER_COUNT (IMU_ATK_ACCEL_FULL_SCALE_G / IMU_ATK_FULL_SCALE_COUNTS)

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 保存当前 PRIMASK 并关闭全局中断，作为与接收中断互斥的短临界区入口。
 */
static uint32_t imu_atk_irq_save(void) {
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	return primask;
}

/*!
 * @brief 恢复进入临界区前的 PRIMASK，支持临界区嵌套。
 */
static void imu_atk_irq_restore(uint32_t primask) {
	__set_PRIMASK(primask);
}

/*!
 * @brief 解析姿态角原始帧：三个小端 int16 按固定系数换算为角度。
 */
static bool imu_atk_decode_angle(const uint8_t *frame, ImuAngle_t *raw) {
	const uint8_t *d;

	/* 1：检查输入指针与帧类型、数据区长度 */
	if ((frame == NULL) || (raw == NULL)) {
		return false;
	}
	if ((frame[IMU_ATK_TYPE_INDEX] != IMU_ATK_TYPE_ANGLE) ||
	    (frame[IMU_ATK_LEN_INDEX] != IMU_ATK_ANGLE_LEN)) {
		return false;
	}

	/* 2：定位数据区，低字节先到，按 int16 符号扩展后换算为角度 */
	d = &frame[IMU_ATK_PAYLOAD_INDEX];
	raw->x_deg = (float)(int16_t)(((uint16_t)d[1] << 8) | (uint16_t)d[0]) * IMU_ATK_DEG_PER_COUNT;
	raw->y_deg = (float)(int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[2]) * IMU_ATK_DEG_PER_COUNT;
	raw->z_deg = (float)(int16_t)(((uint16_t)d[5] << 8) | (uint16_t)d[4]) * IMU_ATK_DEG_PER_COUNT;
	return true;
}

/*!
 * @brief 解析加速度 + 角速度原始帧：6 个小端 int16 按默认量程换算为 g 与 deg/s。
 */
static bool imu_atk_decode_motion(const uint8_t *frame, ImuAngularVelocity_t *angular_velocity,
                                  ImuAcceleration_t *acceleration) {
	const uint8_t *d;

	/* 1：检查输入指针与帧类型、数据区长度 */
	if ((frame == NULL) || (angular_velocity == NULL) || (acceleration == NULL)) {
		return false;
	}
	if ((frame[IMU_ATK_TYPE_INDEX] != IMU_ATK_TYPE_ACCEL_GYRO) ||
	    (frame[IMU_ATK_LEN_INDEX] != IMU_ATK_ACCEL_GYRO_LEN)) {
		return false;
	}

	/* 2：数据区依次为 Ax/Ay/Az/Gx/Gy/Gz，低字节先到，按默认量程换算 */
	d = &frame[IMU_ATK_PAYLOAD_INDEX];
	acceleration->x_g =
	    (float)(int16_t)(((uint16_t)d[1] << 8) | (uint16_t)d[0]) * IMU_ATK_ACCEL_G_PER_COUNT;
	acceleration->y_g =
	    (float)(int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[2]) * IMU_ATK_ACCEL_G_PER_COUNT;
	acceleration->z_g =
	    (float)(int16_t)(((uint16_t)d[5] << 8) | (uint16_t)d[4]) * IMU_ATK_ACCEL_G_PER_COUNT;
	angular_velocity->x_deg_s =
	    (float)(int16_t)(((uint16_t)d[7] << 8) | (uint16_t)d[6]) * IMU_ATK_GYRO_DPS_PER_COUNT;
	angular_velocity->y_deg_s =
	    (float)(int16_t)(((uint16_t)d[9] << 8) | (uint16_t)d[8]) * IMU_ATK_GYRO_DPS_PER_COUNT;
	angular_velocity->z_deg_s =
	    (float)(int16_t)(((uint16_t)d[11] << 8) | (uint16_t)d[10]) * IMU_ATK_GYRO_DPS_PER_COUNT;
	return true;
}

/*!
 * @brief 在临界区内从双缓冲取出一帧，临界区外解析并备份原始角度。
 */
static bool imu_atk_read_raw(Imu_ATK_t *self, ImuAngle_t *raw) {
	uint8_t frame[IMU_ATK_ANGLE_FRAME_LEN];
	bool has_new;
	uint32_t primask;

	/* 1：关中断后从双缓冲读出一帧（交换下标、清标志并拷出），立即退出临界区 */
	primask = imu_atk_irq_save();
	has_new = DoubleBuffer_Read(&self->rx_buf, frame);
	imu_atk_irq_restore(primask);

	/* 2：有新帧则在临界区外解析，成功时更新原始角度备份 */
	if (has_new) {
		ImuAngle_t parsed;

		if (imu_atk_decode_angle(frame, &parsed)) {
			self->raw_deg = parsed;
			self->raw_valid = true;
		}
	}

	/* 3：从未有有效帧时返回失败，否则输出最近一次有效的原始角度 */
	if (!self->raw_valid) {
		return false;
	}

	*raw = self->raw_deg;
	return true;
}

/*!
 * @brief 读取角速度 + 加速度双缓冲，有新帧时解析并成对更新角速度与加速度缓存。
 */
static bool imu_atk_read_motion(Imu_ATK_t *self) {
	uint8_t frame[IMU_ATK_ACCEL_GYRO_FRAME_LEN];
	bool has_new;
	uint32_t primask;

	/* 1：关中断后从双缓冲读出一帧，立即退出临界区 */
	primask = imu_atk_irq_save();
	has_new = DoubleBuffer_Read(&self->accel_gyro_buf, frame);
	imu_atk_irq_restore(primask);

	/* 2：有新帧则在临界区外解析，成功时成对更新角速度与加速度备份 */
	if (has_new) {
		ImuAngularVelocity_t parsed_angular_velocity;
		ImuAcceleration_t parsed_acceleration;

		if (imu_atk_decode_motion(frame, &parsed_angular_velocity, &parsed_acceleration)) {
			self->raw_angular_velocity = parsed_angular_velocity;
			self->raw_acceleration = parsed_acceleration;
			self->raw_motion_valid = true;
		}
	}

	/* 3：从未有有效帧时返回失败，读取接口据此返回 ERR_NO_DATA */
	return self->raw_motion_valid;
}

/*!
 * @brief 读取原始姿态角，叠加基类置偏并归一化到 ±180° 后输出。
 */
static error_code_m imu_atk_get_angle(Imu_t *base, ImuAngle_t *angle) {
	Imu_ATK_t *self = container_of(base, Imu_ATK_t, base);
	ImuAngle_t raw;

	/* 1：取出最新原始角度，尚无有效帧返回 ERR_NO_DATA */
	if (!imu_atk_read_raw(self, &raw)) {
		return ERR_NO_DATA;
	}

	/* 2：叠加置偏并归一化到 ±180° */
	angle->x_deg = Math_Wrap_Deg180(raw.x_deg + base->offset_deg.x_deg);
	angle->y_deg = Math_Wrap_Deg180(raw.y_deg + base->offset_deg.y_deg);
	angle->z_deg = Math_Wrap_Deg180(raw.z_deg + base->offset_deg.z_deg);
	return ERR_NONE;
}

/*!
 * @brief 读取原始姿态角，按“期望角度 − 原始角度”计算并保存基类置偏。
 */
static error_code_m imu_atk_set_angle(Imu_t *base, const ImuAngle_t *angle) {
	Imu_ATK_t *self = container_of(base, Imu_ATK_t, base);
	ImuAngle_t raw;

	/* 1：取出最新原始角度，尚无有效帧返回 ERR_NO_DATA */
	if (!imu_atk_read_raw(self, &raw)) {
		return ERR_NO_DATA;
	}

	/* 2：置偏 = 期望角度 − 原始角度，归一化到 ±180° 后保存到基类 */
	base->offset_deg.x_deg = Math_Wrap_Deg180(angle->x_deg - raw.x_deg);
	base->offset_deg.y_deg = Math_Wrap_Deg180(angle->y_deg - raw.y_deg);
	base->offset_deg.z_deg = Math_Wrap_Deg180(angle->z_deg - raw.z_deg);
	return ERR_NONE;
}

/*!
 * @brief 读取未融合的三轴角速度，单位 deg/s。
 */
static error_code_m imu_atk_get_angular_velocity(Imu_t *base,
                                                 ImuAngularVelocity_t *angular_velocity) {
	Imu_ATK_t *self = container_of(base, Imu_ATK_t, base);

	/* 1：取出最新角速度，尚无有效帧返回 ERR_NO_DATA */
	if (!imu_atk_read_motion(self)) {
		return ERR_NO_DATA;
	}

	/* 2：直接输出最近一次有效的角速度，不做零偏补偿 */
	*angular_velocity = self->raw_angular_velocity;
	return ERR_NONE;
}

/*!
 * @brief 读取未融合的三轴加速度，单位 g。
 */
static error_code_m imu_atk_get_acceleration(Imu_t *base, ImuAcceleration_t *acceleration) {
	Imu_ATK_t *self = container_of(base, Imu_ATK_t, base);

	/* 1：取出最新加速度，尚无有效帧返回 ERR_NO_DATA */
	if (!imu_atk_read_motion(self)) {
		return ERR_NO_DATA;
	}

	/* 2：直接输出最近一次有效的加速度，不做零偏补偿 */
	*acceleration = self->raw_acceleration;
	return ERR_NONE;
}

/*================================================= 内部静态变量 =================================================*/
/*!
 * @brief ATK 惯性模块子类的运行期接口表。
 */
static const ImuOps_t s_imu_atk_ops = {
    .Get_Angle = imu_atk_get_angle,
    .Set_Angle = imu_atk_set_angle,
    .Get_Angular_Velocity = imu_atk_get_angular_velocity,
    .Get_Acceleration = imu_atk_get_acceleration,
};

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 中断侧拆帧：校验帧头、长度与校验和，把完整的姿态角原始帧压入双缓冲。
 */
void Imu_ATK_On_Rx(Imu_ATK_t *self, const uint8_t *buf, uint16_t len) {
	uint16_t i = 0U;

	/* 1：检查输入，非法参数直接丢弃 */
	if ((self == NULL) || (buf == NULL) || (len == 0U)) {
		return;
	}

	/* 2：在接收窗口内逐帧扫描，剩余字节不足一帧头加固定开销时停止 */
	while ((uint16_t)(i + IMU_ATK_FRAME_OVERHEAD) <= len) {
		uint8_t type;
		uint8_t dlen;
		uint16_t total;
		uint8_t sum = 0U;

		/* 帧头不匹配则滑动一字节重新同步 */
		if ((buf[i] != IMU_ATK_HEADER_0) || (buf[i + 1U] != IMU_ATK_HEADER_1)) {
			i++;
			continue;
		}

		/* 3：读取 TYPE/LEN 得到整帧长度；长度非法或窗口内为残帧时滑动重同步，
         *    不跨窗口拼接，也不写入缓冲 */
		type = buf[i + IMU_ATK_TYPE_INDEX];
		dlen = buf[i + IMU_ATK_LEN_INDEX];
		total = (uint16_t)(dlen + IMU_ATK_FRAME_OVERHEAD);
		if ((dlen > IMU_ATK_MAX_DATA_LEN) || ((uint16_t)(i + total) > len)) {
			i++;
			continue;
		}

		/* 4：校验和：前面所有字节之和的低 8 位应等于末字节，否则滑动重同步 */
		for (uint16_t k = 0U; k < (uint16_t)(total - 1U); k++) {
			sum = (uint8_t)(sum + buf[i + k]);
		}
		if (sum != buf[i + total - 1U]) {
			i++;
			continue;
		}

		/* 5：按 TYPE 把完整帧拷入对应双缓冲；写比读快时覆盖写槽，整帧拷完才置新帧标志 */
		if ((type == IMU_ATK_TYPE_ANGLE) && (dlen == IMU_ATK_ANGLE_LEN)) {
			DoubleBuffer_Push(&self->rx_buf, &buf[i]);
		} else if ((type == IMU_ATK_TYPE_ACCEL_GYRO) && (dlen == IMU_ATK_ACCEL_GYRO_LEN)) {
			DoubleBuffer_Push(&self->accel_gyro_buf, &buf[i]);
		}
		i = (uint16_t)(i + total);
	}
}

/*!
 * @brief 初始化基类与双缓冲，启动 UART ToIdle DMA 接收后绑定 ATK 子类 Ops 表。
 */
error_code_m Imu_ATK_Init(Imu_ATK_t *self, hal_uart_handle_t *uart) {
	/* 1：检查输入参数 */
	if ((self == NULL) || (uart == NULL)) {
		return ERR_PARAM;
	}

	/* 2：初始化 IMU 基类（清空 Ops 与置偏） */
	if (Imu_Init(&self->base) != ERR_NONE) {
		return ERR_FAIL;
	}

	/* 3：绑定双缓冲存储并清空姿态角、角速度与加速度备份 */
	DoubleBuffer_Init(&self->rx_buf, self->rx_storage, (uint16_t)IMU_ATK_ANGLE_FRAME_LEN);
	DoubleBuffer_Init(&self->accel_gyro_buf, self->accel_gyro_storage,
	                  (uint16_t)IMU_ATK_ACCEL_GYRO_FRAME_LEN);
	self->raw_deg.x_deg = 0.0f;
	self->raw_deg.y_deg = 0.0f;
	self->raw_deg.z_deg = 0.0f;
	self->raw_valid = false;
	self->raw_angular_velocity.x_deg_s = 0.0f;
	self->raw_angular_velocity.y_deg_s = 0.0f;
	self->raw_angular_velocity.z_deg_s = 0.0f;
	self->raw_acceleration.x_g = 0.0f;
	self->raw_acceleration.y_g = 0.0f;
	self->raw_acceleration.z_g = 0.0f;
	self->raw_motion_valid = false;
	self->uart = uart;

	/* 4：UART/DMA/时钟/NVIC 由 CubeMX 生成配置，这里只启动 ToIdle DMA 接收 */
	if (HAL_UART_ReceiveToIdle_DMA(uart, self->dma_buf, IMU_ATK_DMA_BUF_SIZE) != HAL_OK) {
		return ERR_FAIL;
	}

	/* 5：绑定 ATK 子类 Ops 表 */
	self->base.ops = &s_imu_atk_ops;
	return ERR_NONE;
}
