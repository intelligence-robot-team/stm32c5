/**
 ******************************************************************************
 * @file    chassis_task.c
 * @brief   底盘执行任务实现：唯一负责里程计周期更新与 ChassisCmd_t 执行（电机命令唯一执行者）。
 *
 * 每个 5 ms 周期：
 *   1. ChassisOdometry_Update()（读四轮增量 + IMU 航向，并自动发起下周期位置查询）；
 *   2. 从 PubSub 取最新 ChassisCmd_t（LATEST）并缓存；
 *   3. 收到过命令就持续执行最后一条；从未收到命令时下发零车体速度；
 *   4. 组装 Chassis_Feedback_t 发布到双缓冲快照。
 *
 * 命令有两个来源：
 *   - command_task：转换后的直接车体速度（遥控 mode 4）；
 *   - motion_control_task：运动闭环每 5 ms 算出的车体速度（同样以 ChassisCmd_t 发布）。
 * 两者都只有收到的新命令才会改变底盘输出；断连时 command_task 会发布零速覆盖缓存。
 ******************************************************************************
 */

#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "time_service.h"
#include "chassis_cmd.h"
#include "chassis_feedback.h"
#include "topics.h"
#include "pubsub.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include <stdbool.h>
#include <string.h>

static void chassis_stop(void)
{
    const MecanumVelocity_t zero = {0.0f, 0.0f, 0.0f};

    (void)ChassisControl_SetBodyVelocity(&zero);
}

static void chassis_apply_cmd(const ChassisCmd_t *cmd)
{
    switch (cmd->mode)
    {
    case CHASSIS_MODE_BODY:
    {
        MecanumVelocity_t body = {
            .vx_mm_s  = (float)cmd->u.body.vx_mm_s,
            .vy_mm_s  = (float)cmd->u.body.vy_mm_s,
            .wz_rad_s = cmd->u.body.wz_rad_s,
        };

        (void)ChassisControl_SetBodyVelocity(&body);
        break;
    }

    case CHASSIS_MODE_MOTOR:
        (void)ChassisControl_SetWheelSpeed(cmd->u.motor_rpm);
        break;

    default: /* 非法模式：停转 */
        chassis_stop();
        break;
    }
}

static void chassis_task_entry(void *arg)
{
    TickType_t   last_wake = xTaskGetTickCount();
    ChassisCmd_t latest_cmd;
    ChassisCmd_t incoming;
    bool         have_cmd = false;

    (void)arg;
    memset(&latest_cmd, 0, sizeof(latest_cmd));

    for (;;)
    {
        error_code_t       odom_err;
        Chassis_Feedback_t feedback;

        /* 周期初：里程计模块读电机位置与 IMU 航向更新世界系位姿，并自动发起下周期查询 */
        odom_err = ChassisOdometry_Update();

        if (PubSub_Receive(&g_sub_chassis_cmd, &incoming, 0U) == PUBSUB_OK)
        {
            latest_cmd = incoming; /* 新消息到来才替换缓存 */
            have_cmd   = true;
        }

        memset(&feedback, 0, sizeof(feedback));
        feedback.stamp_ms   = Time_NowMs();
        feedback.odom_err   = odom_err;
        feedback.cmd_active = false;
        feedback.cmd_mode   = CHASSIS_MODE_BODY;
        (void)ChassisOdometry_GetPose(&feedback.pose);

        if (have_cmd)
        {
            feedback.cmd_active = true;
            feedback.cmd_mode   = latest_cmd.mode;
            chassis_apply_cmd(&latest_cmd);
        }
        else
        {
            chassis_stop();
        }

        ChassisFeedback_Publish(&feedback);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_TASK_PERIOD_MS));
    }
}

error_code_t ChassisTask_Init(void)
{
    BaseType_t ok;

    ok = xTaskCreate(chassis_task_entry, "chassis", APP_CHASSIS_STACK_WORDS, NULL,
                     APP_CHASSIS_PRIORITY, NULL);
    return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
