/*!
 * @file    time_service.c
 * @brief   系统时间服务实现：DWT 微秒计数、FreeRTOS 毫秒计数。
 */

#include "time_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32_hal.h"

/*================================================= 宏定义 =================================================*/
#define TIME_MIN_CPU_HZ (1000000U) /*!< Time_Init 要求的最低 CPU 时钟，单位 Hz。 */
#define TIME_US_PER_S (1000000ULL) /*!< 每秒微秒数，用于 cycle 换算 us。 */

/*================================================= 内部静态变量 =================================================*/
static uint32_t s_cpu_hz = 0U; /*!< Time_Init 记录的 CPU 时钟，单位 Hz；0 表示未初始化。 */

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 检查 CPU 时钟后使能 DWT 周期计数器，并记录 CPU 时钟。
 */
error_code_m Time_Init(void) {
	/* 1：CPU 时钟过低时无法可靠换算，拒绝初始化 */
	if (SystemCoreClock < TIME_MIN_CPU_HZ) {
		return ERR_STATE;
	}

	/* 2：打开调试跟踪使能，确认 DWT 支持周期计数 */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) {
		return ERR_FAIL;
	}

	/* 3：清零计数器并使能 CYCCNT，同步后读回确认 */
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	__DSB();
	__ISB();
	if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
		return ERR_FAIL;
	}

	/* 4：记录 CPU 时钟供微秒换算使用 */
	s_cpu_hz = SystemCoreClock;
	return ERR_NONE;
}

/*!
 * @brief 把 DWT 周期计数按 CPU 时钟换算为微秒；未初始化时返回 0。
 */
uint32_t Time_Now_Us(void) {
	/* 1：未初始化时无法换算，返回 0 */
	if (s_cpu_hz == 0U) {
		return 0U;
	}

	/* 2：64 位乘法避免 cycle * 1e6 溢出，结果取低 32 位允许回绕 */
	return (uint32_t)(((uint64_t)DWT->CYCCNT * TIME_US_PER_S) / s_cpu_hz);
}

/*!
 * @brief 由 FreeRTOS tick 换算毫秒计数。
 */
uint32_t Time_Now_Ms(void) {
	/* 1：tick 计数乘以每 tick 毫秒数，无符号乘法回绕安全 */
	return (uint32_t)xTaskGetTickCount() * (uint32_t)portTICK_PERIOD_MS;
}
