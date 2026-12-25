/**
 ******************************************************************************
 * @file    control_task.c
 * @brief   唯一周期控制任务：读里程计、处理统一命令、算速度、唯一出口发速度。
 *
 * 固定 5 ms 一拍，顺序固定：
 *   1. ChassisOdometry_GetPose(&pose)：消费已经到达的电机位置应答 + IMU，更新并返回位姿；
 *   2. 从 PubSub 取 MotionCmd_t（command_task 只在指令变化时发布）：
 *        STOP / MOVE_TO_POSE / HEADING_SPEED / WORLD_VELOCITY → Motion_SetMode()
 *        BODY_VELOCITY → 本任务记录车体系速度直通（同时复位 Motion）
 *   3. 算出本拍车体系速度：
 *        BODY_VELOCITY → 命令速度
 *        其余          → Motion_Calc(&pose, dt_s, &velocity, NULL) 按当前模式算速度
 *   4. 所有模式最后都调用同一个接口 ChassisControl_SetBodyVelocity()；
 *   5. 请求下一次里程计（Motor_RequestPosition ×4），不等待应答；
 *   6. 通过 PubSub 发布 MecanumPose_t 位姿，由 command_task 转发上位机。
 *
 * 只有 control_task 一个周期控制任务、只有 ChassisControl_SetBodyVelocity() 一个电机
 * 输出真值入口。周期内先读上周期已到达的数据、本拍末再发下一次查询，因此采样时刻
 * 固定，不会因等待 CAN 回复而抖动。
 ******************************************************************************
 */

#include "control_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "motion_cmd.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include "motion.h"
#include "topics.h"
#include "pubsub.h"
#include <stdbool.h>

static const MecanumVelocity_t s_zero_velocity = {0.0f, 0.0f, 0.0f};

/* control_task 自己的命令订阅者与队列存储。FreeRTOS 静态队列存储区要求按
 * portBYTE_ALIGNMENT 对齐。 */
static Subscriber_t s_motion_sub;
static _Alignas(8) uint8_t s_motion_buf[sizeof(MotionCmd_t)];

static void control_task_entry(void *arg)
{
    TickType_t             last_wake = xTaskGetTickCount();
    const float            dt_s      = (float)APP_CONTROL_PERIOD_MS / 1000.0f;
    const MotionSetpoint_t idle      = {.mode = MOTION_MODE_IDLE};
    MecanumVelocity_t      body_velocity = s_zero_velocity; /* 非零表示 BODY 直通 */

    if (PubSub_Subscribe(&g_motion_topic, &s_motion_sub, 1U, PUBSUB_LATEST,
                         s_motion_buf, sizeof(s_motion_buf)) != PUBSUB_OK)
    {
        vTaskDelete(NULL);
        return;
    }
    Motion_SetMode(&idle);

    for (;;)
    {
        MecanumPose_t     pose = {0.0f, 0.0f, 0.0f};
        MecanumVelocity_t velocity = s_zero_velocity;
        MotionCmd_t       cmd;
        error_code_t      odom_err;

        /* 1. 只消费上一拍已到达的数据并积分，不等待、不发新请求。 */
        odom_err = ChassisOdometry_GetPose(&pose);

        /* 2. 取新命令（同一指令的心跳已由 command_task 过滤，不重复发布）。 */
        if (PubSub_Receive(&s_motion_sub, &cmd, 0U) == PUBSUB_OK)
        {
            MotionSetpoint_t setpoint = {0};
            error_code_t     err      = ERR_NONE;

            body_velocity = s_zero_velocity;

            switch (cmd.type)
            {
            case MOTION_CMD_STOP:
                setpoint.mode = MOTION_MODE_IDLE;
                break;
            case MOTION_CMD_MOVE_TO_POSE:
                setpoint.mode   = MOTION_MODE_MOVE_TO_POSE;
                setpoint.u.pose = cmd.u.pose;
                break;
            case MOTION_CMD_HEADING_SPEED:
                setpoint.mode      = MOTION_MODE_HEADING_SPEED;
                setpoint.u.heading = cmd.u.heading;
                break;
            case MOTION_CMD_WORLD_VELOCITY:
                setpoint.mode             = MOTION_MODE_WORLD_VELOCITY;
                setpoint.u.world_velocity = cmd.u.world_velocity;
                break;
            case MOTION_CMD_BODY_VELOCITY:
                err = Motion_SetMode(&idle);
                if (err == ERR_NONE)
                {
                    body_velocity = cmd.u.body_velocity;
                }
                break;
            default:
                err = ERR_PARAM;
                break;
            }

            if ((err == ERR_NONE) && (cmd.type != MOTION_CMD_BODY_VELOCITY))
            {
                err = Motion_SetMode(&setpoint);
            }

            if (err != ERR_NONE)
            {
                Motion_SetMode(&idle);
                body_velocity = s_zero_velocity;
            }
        }

        /* 3. 算出本拍车体系速度。 */
        if ((body_velocity.vx_mm_s != 0.0f) ||
            (body_velocity.vy_mm_s != 0.0f) ||
            (body_velocity.wz_rad_s != 0.0f))
        {
            velocity = body_velocity;
        }
        else if (odom_err == ERR_NONE)
        {
            if (Motion_Calc(&pose, dt_s, &velocity, NULL) != ERR_NONE)
            {
                velocity = s_zero_velocity;
                Motion_SetMode(&idle);
            }
        }

        /* 4. 唯一电机出口。 */
        ChassisControl_SetBodyVelocity(&velocity);

        /* 5. 本拍末发起下一周期位置查询，不等待应答。 */
        ChassisOdometry_RequestNext();

        /* 6. 发布位姿给 command_task。 */
        PubSub_Publish(&g_feedback_topic, &pose,
                       pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CONTROL_PERIOD_MS));
    }
}

error_code_t ControlTask_Init(void)
{
    BaseType_t ok;

    /* 反馈 Topic 由生产者 control_task 初始化；仿真复位先 deinit 清理旧锁与订阅表。 */
    PubSub_TopicDeinit(&g_feedback_topic);
    if (PubSub_TopicInit(&g_feedback_topic, sizeof(MecanumPose_t)) != PUBSUB_OK)
    {
        return ERR_FAIL;
    }

    ok = xTaskCreate(control_task_entry, "control", APP_CONTROL_STACK_WORDS, NULL,
                     APP_CONTROL_PRIORITY, NULL);
    return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
