/**
 ******************************************************************************
 * @file    app_time.h
 * @brief   应用层毫秒时基：基于 FreeRTOS tick，供遥测采样时间使用。
 ******************************************************************************
 */

#ifndef APP_TIME_H
#define APP_TIME_H

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

/* 当前时刻（ms，uint32 回绕安全）：差值比较用 (uint32_t)(now - stamp) <= timeout */
static inline uint32_t App_NowMs(void)
{
    return (uint32_t)xTaskGetTickCount() * (uint32_t)portTICK_PERIOD_MS;
}

#endif /* APP_TIME_H */
