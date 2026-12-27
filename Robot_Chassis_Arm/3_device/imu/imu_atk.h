/*!
 * @file    imu_atk.h
 * @brief   正点原子 ATK 惯性模块子类：UART DMA 空闲接收、原始帧双缓冲与读时解析。
 *
 * 中断侧 Imu_ATK_On_Rx 只拆帧，把完整的姿态角帧、加速度 + 角速度帧压入各自的双缓冲；
 * 任务侧 Imu_ATK_Init 启动 ToIdle DMA 接收，读取时才解析角度、角速度与加速度。
 * 姿态角带置偏，角速度和加速度为未经融合、未做零偏补偿的测量值。
 * 角速度和加速度来自同一个 TYPE=0x03 帧：读取任一个接口都会同时刷新两者缓存。
 */

#ifndef IMU_ATK_H
#define IMU_ATK_H

#include "imu.h"
#include "double_buffer.h"
#include "stm32_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_ATK_DMA_BUF_SIZE (64U)         /*!< UART ToIdle DMA 接收缓冲字节数。 */
#define IMU_ATK_ANGLE_FRAME_LEN (11U)      /*!< 姿态角帧总长度，含帧头与校验和。 */
#define IMU_ATK_ACCEL_GYRO_FRAME_LEN (17U) /*!< 加速度 + 角速度帧总长度，含帧头与校验和。 */

/*================================================= 类型定义 =================================================*/
typedef struct Imu_ATK_t Imu_ATK_t;

/*!
 * @brief 正点原子 ATK 惯性模块子类对象。
 */
struct Imu_ATK_t {
	Imu_t base; /*!< 继承的 IMU 基类，必须是首个成员。 */

	DoubleBuffer_t rx_buf;                          /*!< 通用双缓冲控制块：中断写入、任务读出。 */
	uint8_t rx_storage[2][IMU_ATK_ANGLE_FRAME_LEN]; /*!< 双缓冲的两块原始帧存储。 */
	DoubleBuffer_t accel_gyro_buf; /*!< 加速度 + 角速度双缓冲控制块：中断写入、任务读出。 */
	uint8_t accel_gyro_storage[2][IMU_ATK_ACCEL_GYRO_FRAME_LEN]; /*!< 该双缓冲的两块原始帧存储。 */

	ImuAngle_t raw_deg; /*!< 最近一次解析成功的原始角度（未叠加置偏），无新帧时沿用。 */
	bool raw_valid;     /*!< 是否已有解析成功的原始角度。 */
	ImuAngularVelocity_t raw_angular_velocity; /*!< 最近一次解析成功的角速度，无新帧时沿用。 */
	ImuAcceleration_t raw_acceleration;        /*!< 最近一次解析成功的加速度，无新帧时沿用。 */
	bool raw_motion_valid;                     /*!< 是否已有解析成功的角速度和加速度。 */

	hal_uart_handle_t *uart;               /*!< BSP 注入的 UART 句柄。 */
	uint8_t dma_buf[IMU_ATK_DMA_BUF_SIZE]; /*!< ToIdle DMA 接收缓冲。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化 ATK 惯性模块子类：初始化基类、绑定双缓冲并启动 UART ToIdle DMA 接收。
 * UART/DMA/时钟/NVIC 由 CubeMX 生成配置，本函数只启动接收。
 * @param self ATK 惯性模块对象。
 * @param uart BSP 提供的 UART 句柄。
 * @return ERR_NONE 成功；参数为空返回 ERR_PARAM；基类初始化或 DMA 接收启动失败返回 ERR_FAIL。
 */
error_code_m Imu_ATK_Init(Imu_ATK_t *self, hal_uart_handle_t *uart);

/*!
 * @brief 中断侧入口：拆帧并校验格式，把完整的姿态角帧、加速度 + 角速度帧压入各自双缓冲。
 * 残缺或格式不合法的帧不写入缓冲区；不做数值解析，解析在读取接口中按需进行。
 * @param self ATK 惯性模块对象。
 * @param buf 本次 DMA/IDLE 事件收到的原始字节。
 * @param len 本次收到的字节数。
 * @return None。
 */
void Imu_ATK_On_Rx(Imu_ATK_t *self, const uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* IMU_ATK_H */
