/**
 ******************************************************************************
 * @file    chassis_feedback.c
 * @brief   应用遥测快照双缓冲实现（control_task 单写者 + 临界区拷贝）。
 ******************************************************************************
 */

#include "chassis_feedback.h"
#include "FreeRTOS.h"
#include "task.h"

static Chassis_Feedback_t s_slots[2];
static volatile uint8_t   s_active_idx = 0U;
static volatile uint32_t  s_seq        = 0U;

void ChassisFeedback_Publish(const Chassis_Feedback_t *feedback)
{
    uint8_t write_idx;

    if (feedback == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    write_idx = (uint8_t)(s_active_idx ^ 1U);
    taskEXIT_CRITICAL();

    s_slots[write_idx] = *feedback;

    taskENTER_CRITICAL();
    s_active_idx = write_idx;
    s_seq++;
    taskEXIT_CRITICAL();
}

bool ChassisFeedback_GetLatest(Chassis_Feedback_t *out_feedback)
{
    bool valid = false;

    if (out_feedback == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (s_seq != 0U)
    {
        *out_feedback = s_slots[s_active_idx];
        valid         = true;
    }
    taskEXIT_CRITICAL();
    return valid;
}
