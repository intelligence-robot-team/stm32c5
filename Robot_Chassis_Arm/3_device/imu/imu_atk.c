/*!
 * @file    imu_atk.c
 * @brief   正点原子 ATK 惯性模块子类实现：DMA+IDLE 接收、通用双缓冲、读时解析与置偏。
 *
 * 协议帧：55 55 | TYPE | LEN | DATA... | SUM，整帧长度 = LEN + 5，SUM 为前面所有字节之和的低 8 位。
 * 当前只接收 TYPE=0x01、LEN=6 的姿态角帧，数据区为 roll/pitch/yaw 三个 int16（低字节在前）。
 * 中断侧只做拆帧与格式校验，把整帧压入通用双缓冲；任务侧在 Imu_Get_Angle/Imu_Set_Angle
 * 读取时才解析角度并叠加置偏。
 */

#include "imu_atk.h"
#include "math_utils.h"

/*================================================= 宏定义 =================================================*/
#define IMU_ATK_HEADER_0 (0x55U)    /*!< 帧头第 1 字节。 */
#define IMU_ATK_HEADER_1 (0x55U)    /*!< 帧头第 2 字节。 */
#define IMU_ATK_TYPE_ANGLE (0x01U)  /*!< 姿态角帧类型。 */
#define IMU_ATK_ANGLE_LEN (6U)      /*!< 姿态角帧数据区字节数：3 轴 × int16。 */
#define IMU_ATK_MAX_DATA_LEN (12U)  /*!< 数据区长度合法上限，超过视为残帧。 */
#define IMU_ATK_FRAME_OVERHEAD (5U) /*!< 帧头 2 字节 + TYPE + LEN + SUM。 */
#define IMU_ATK_TYPE_INDEX (2U)     /*!< TYPE 在帧中的下标。 */
#define IMU_ATK_LEN_INDEX (3U)      /*!< LEN 在帧中的下标。 */
#define IMU_ATK_PAYLOAD_INDEX (4U)  /*!< 数据区起始下标。 */
#define IMU_ATK_DEG_PER_COUNT (180.0f / 32768.0f) /*!< 角度换算系数：32768 count 对应 180°。 */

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

/*================================================= 内部静态变量 =================================================*/
/*!
 * @brief ATK 惯性模块子类的运行期接口表。
 */
static const ImuOps_t s_imu_atk_ops = {
    .Get_Angle = imu_atk_get_angle,
    .Set_Angle = imu_atk_set_angle,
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

		/* 5：只接收姿态角帧，整帧拷入通用双缓冲；写比读快时覆盖写槽，整帧拷完才置新帧标志 */
		if ((type == IMU_ATK_TYPE_ANGLE) && (dlen == IMU_ATK_ANGLE_LEN)) {
			DoubleBuffer_Push(&self->rx_buf, &buf[i]);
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

	/* 3：绑定双缓冲存储并清空原始角度备份 */
	DoubleBuffer_Init(&self->rx_buf, self->rx_storage, (uint16_t)IMU_ATK_ANGLE_FRAME_LEN);
	self->raw_deg.x_deg = 0.0f;
	self->raw_deg.y_deg = 0.0f;
	self->raw_deg.z_deg = 0.0f;
	self->raw_valid = false;
	self->uart = uart;

	/* 4：UART/DMA/时钟/NVIC 由 CubeMX 生成配置，这里只启动 ToIdle DMA 接收 */
	if (HAL_UART_ReceiveToIdle_DMA(uart, self->dma_buf, IMU_ATK_DMA_BUF_SIZE) != HAL_OK) {
		return ERR_FAIL;
	}

	/* 5：绑定 ATK 子类 Ops 表 */
	self->base.ops = &s_imu_atk_ops;
	return ERR_NONE;
}
