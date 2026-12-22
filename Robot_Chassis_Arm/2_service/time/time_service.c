/**
 ******************************************************************************
 * @file    time_service.c
 * @brief   系统时间服务实现：DWT 微秒计数、FreeRTOS 毫秒计数。
 ******************************************************************************
 */

#include "time_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32_hal.h"

static uint32_t s_cpu_hz = 0U;

error_code_t Time_Init(void)
{
    if (SystemCoreClock < 1000000U)
    {
        return ERR_STATE;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U)
    {
        return ERR_FAIL;
    }

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        return ERR_FAIL;
    }

    s_cpu_hz = SystemCoreClock;
    return ERR_NONE;
}

uint32_t Time_NowUs(void)
{
    if (s_cpu_hz == 0U)
    {
        return 0U;
    }

    return (uint32_t)(((uint64_t)DWT->CYCCNT * 1000000ULL) / s_cpu_hz);
}

uint32_t Time_NowMs(void)
{
    return (uint32_t)xTaskGetTickCount() * (uint32_t)portTICK_PERIOD_MS;
}
