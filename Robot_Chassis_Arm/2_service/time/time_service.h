/**
 ******************************************************************************
 * @file    time_service.h
 * @brief   系统时间服务：微秒计数（DWT CYCCNT）+ 毫秒计数（FreeRTOS tick）。
 *
 * - Time_NowUs()：读取 Cortex-M DWT->CYCCNT，按 SystemCoreClock 换算成 us；
 *   使用前必须调用一次 Time_Init() 使能 DWT 周期计数器。
 * - Time_NowMs()：由 FreeRTOS tick 换算成 ms，任务上下文调用即可，不需要 Init。
 *
 * 两个接口都返回 uint32_t，允许自然回绕；计算间隔请用无符号差值：
 *     (uint32_t)(Time_NowMs() - last_ms) <= timeout_ms
 * 144 MHz 下 DWT 周期计数器 2^32 个 cycle 约 29.8 s 回绕一次（us 值同步回绕）；
 * FreeRTOS 1 kHz tick 的 ms 计数约 49.7 天回绕一次。
 ******************************************************************************
 */

#ifndef TIME_SERVICE_H
#define TIME_SERVICE_H

#include <stdint.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 使能 DWT CYCCNT 并记录当前 CPU 时钟；应在 App_Init 中、任务启动前调用一次。 */
error_code_t Time_Init(void);

/* 微秒计数：依赖 Time_Init 使能的 DWT；未初始化时返回 0，溢出/回绕见文件头说明。 */
uint32_t Time_NowUs(void);

/* 毫秒计数：xTaskGetTickCount() * portTICK_PERIOD_MS，uint32 回绕安全。 */
uint32_t Time_NowMs(void);

#ifdef __cplusplus
}
#endif

#endif /* TIME_SERVICE_H */
