/**
 ******************************************************************************
 * @file    motion_control_task.c
 * @brief   运动闭环任务：IDLE = 车不动，RUNNING = 正在执行运动；每 5 ms 一拍。
 *
 *   IDLE    ：车停止（上电 / 收到 STOP / MoveToPose 到位）。不计算、不发布。
 *             没消息 → 保持；新命令 → motion_set_mode() 统一设置模式：
 *             STOP 留 IDLE，运动模式成功则显式切到 RUNNING。
 *             已完成/已停止命令的重复下发不重新启动。
 *   RUNNING ：正在执行一条运动指令。每拍调 Motion_UpdateVelocity()，把输出参数 velocity
 *             作为 ChassisCmd_t（BODY）发布给 chassis_task；Motion_IsDone()（MoveToPose 到位）
 *             → IDLE。只有新的运动命令或显式 STOP 会改变执行，不做超时停车。
 *
 * motion_set_mode() 统一处理 STOP 和三种运动模式：只调 Motion_Stop / Motion_MoveToPose /
 * Motion_SetHeadingSpeed / Motion_SetWorldVelocity，不算 PID；同一意图的重复下发不重复设置。
 * 本任务不直接写电机（Motion_Stop 的即时零速除外）。
 ******************************************************************************
 */

#include "motion_control_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "motion_cmd.h"
#include "chassis_cmd.h"
#include "topics.h"
#include "pubsub.h"
#include "motion.h"
#include <stdbool.h>
#include <string.h>

/* 状态机的两个状态 */
typedef enum
{
    MOTION_TASK_IDLE = 0,  /* 车停止：不计算、不发布 */
    MOTION_TASK_RUNNING,   /* 正在执行运动指令：每 5 ms 算一次并发布速度 */
} MotionTaskState_t;

/* motion_set_mode() 的结果：设置后任务应该处于哪个状态 */
typedef enum
{
    MOTION_SET_MODE_OK = 0, /* 运动模式设置成功（设置函数返回 ERR_NONE）→ RUNNING */
    MOTION_SET_MODE_STOPPED,     /* STOP 设置成功（已 Motion_Stop）→ IDLE */
    MOTION_SET_MODE_FAILED,      /* 指令非法或设置函数返回错误 → IDLE */
} MotionSetModeResult_t;

/* 比较两条命令是否属于同一次执行意图（同 cmd_id + 同 type + 同参数）。
 * cmd_id 不同 → 生产者发出了新命令（即使参数一样）→ false，需要重新设置模式；
 * cmd_id/type/参数都相同 → 同一次意图的重复下发 → true，不重新设置模式。 */
static bool motion_cmd_same_intent(const MotionCmd_t *a, const MotionCmd_t *b)
{
    if (a->cmd_id != b->cmd_id)
    {
        return false;
    }

    if (a->type != b->type)
    {
        return false;
    }

    switch (a->type)
    {
    case MOTION_CMD_STOP:
        return true;

    case MOTION_CMD_MOVE_TO_POSE:
        return (a->u.pose.x_mm == b->u.pose.x_mm) &&
               (a->u.pose.y_mm == b->u.pose.y_mm) &&
               (a->u.pose.yaw_deg == b->u.pose.yaw_deg);

    case MOTION_CMD_HEADING_SPEED:
        return (a->u.heading.vx_mm_s == b->u.heading.vx_mm_s) &&
               (a->u.heading.vy_mm_s == b->u.heading.vy_mm_s) &&
               (a->u.heading.heading_deg == b->u.heading.heading_deg);

    case MOTION_CMD_WORLD_VELOCITY:
        return (a->u.world_velocity.vx_mm_s == b->u.world_velocity.vx_mm_s) &&
               (a->u.world_velocity.vy_mm_s == b->u.world_velocity.vy_mm_s) &&
               (a->u.world_velocity.wz_rad_s == b->u.world_velocity.wz_rad_s);

    default:
        return false;
    }
}

/*
 * 读出指令并设置 Motion 服务的模式和目标：统一处理 STOP 和三种运动模式。
 * 只调 Motion_Stop / Motion_MoveToPose / Motion_SetHeadingSpeed / Motion_SetWorldVelocity，
 * 不算 PID、不出速度。
 * 返回 MOTION_SET_MODE_OK = 运动模式设置成功（设置函数返回 ERR_NONE）→ RUNNING；
 *      MOTION_SET_MODE_STOPPED = STOP 已 Motion_Stop → IDLE；
 *      MOTION_SET_MODE_FAILED  = 指令非法或设置函数返回错误（如未初始化、参数 NaN）→ IDLE。
 */
static MotionSetModeResult_t motion_set_mode(const MotionCmd_t *cmd)
{
    error_code_t err = ERR_NONE;

    switch (cmd->type)
    {
    case MOTION_CMD_STOP:
        Motion_Stop();
        return MOTION_SET_MODE_STOPPED;

    case MOTION_CMD_MOVE_TO_POSE:
        /* 只读位姿、规划参考轨迹、置模式；第一拍输出由 UpdateVelocity 算 */
        err = Motion_MoveToPose(&cmd->u.pose);
        break;

    case MOTION_CMD_HEADING_SPEED:
        /* 只保存目标 vx/vy/heading 并复位 yaw PID */
        err = Motion_SetHeadingSpeed(cmd->u.heading.vx_mm_s,
                                     cmd->u.heading.vy_mm_s,
                                     cmd->u.heading.heading_deg);
        break;

    case MOTION_CMD_WORLD_VELOCITY:
        /* 只保存世界系速度目标并置模式 */
        err = Motion_SetWorldVelocity(&cmd->u.world_velocity);
        break;

    default:
        Motion_Stop();
        return MOTION_SET_MODE_FAILED;
    }

    if (err != ERR_NONE)
    {
        Motion_Stop();
        return MOTION_SET_MODE_FAILED;
    }
    return MOTION_SET_MODE_OK;
}

/* 车体系速度四舍五入成 ChassisCmd_t 的整数 mm/s 字段 */
static int32_t motion_round_mm_s(float value)
{
    return (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

/* 把本拍车体系速度作为 ChassisCmd_t（BODY）发布给 chassis_task */
static void motion_publish_body_velocity(float vx_mm_s, float vy_mm_s, float wz_rad_s)
{
    ChassisCmd_t cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.mode            = CHASSIS_MODE_BODY;
    cmd.u.body.vx_mm_s  = motion_round_mm_s(vx_mm_s);
    cmd.u.body.vy_mm_s  = motion_round_mm_s(vy_mm_s);
    cmd.u.body.wz_rad_s = wz_rad_s;
    (void)PubSub_Publish(&g_topic_chassis_cmd, &cmd,
                         pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), NULL);
}

/* RUNNING 的单拍：UpdateVelocity 算速度 → 发布 ChassisCmd_t；MoveToPose 到位 → IDLE */
static void motion_run_step(MotionTaskState_t *state, float dt_s)
{
    MecanumVelocity_t velocity;

    if (Motion_UpdateVelocity(dt_s, &velocity) == ERR_NONE)
    {
        motion_publish_body_velocity(velocity.vx_mm_s, velocity.vy_mm_s,
                                     velocity.wz_rad_s);
    }
    if (Motion_IsDone()) /* MoveToPose 到位：本拍已发零速 */
    {
        *state = MOTION_TASK_IDLE;
    }
}

static void motion_control_task_entry(void *arg)
{
    TickType_t        last_wake = xTaskGetTickCount();
    MotionCmd_t       incoming_cmd;
    MotionCmd_t       latched_cmd; /* 最近接受的命令：cmd_id + 模式 + 目标 */
    bool              latched_valid = false;
    MotionTaskState_t state = MOTION_TASK_IDLE;
    const float       dt_s  = (float)APP_TASK_PERIOD_MS / 1000.0f;

    (void)arg;
    memset(&latched_cmd, 0, sizeof(latched_cmd));

    for (;;)
    {
        bool got_new = (PubSub_Receive(&g_sub_motion_cmd, &incoming_cmd, 0U) == PUBSUB_OK);

        switch (state)
        {
        /* IDLE（车不动）：
         *   无新消息 → 保持；
         *   已停止/已完成命令的重复下发 → 保持 IDLE（不重启）；
         *   新指令 → motion_set_mode() 统一设置：
         *       MOTION_SET_MODE_OK → 显式切到 RUNNING（下一拍开始算）；
         *       MOTION_SET_MODE_STOPPED → 记住命令，保持 IDLE；
         *       MOTION_SET_MODE_FAILED  → 不记住，保持 IDLE。 */
        case MOTION_TASK_IDLE:
            if (!got_new)
            {
                break;
            }
            if (latched_valid && motion_cmd_same_intent(&incoming_cmd, &latched_cmd))
            {
                break;
            }

            switch (motion_set_mode(&incoming_cmd))
            {
            case MOTION_SET_MODE_OK:
                latched_cmd = incoming_cmd;
                latched_valid = true;
                state = MOTION_TASK_RUNNING; /* 显式切换：IDLE → RUNNING */
                break;

            case MOTION_SET_MODE_STOPPED:
                latched_cmd = incoming_cmd;
                latched_valid = true;
                /* STOP：车已停，保持 IDLE */
                break;

            default: /* MOTION_SET_MODE_FAILED */
                /* 非法指令 / 设置函数返回错误：留在 IDLE，不记住 */
                break;
            }
            break;

        /* RUNNING（正在执行运动）：
         *   新指令 → motion_set_mode() 统一设置：
         *       MOTION_SET_MODE_OK → 留在 RUNNING 并算本拍；
         *       MOTION_SET_MODE_STOPPED / FAILED → 发零速并回 IDLE；
         *   同一次意图的重复下发 → 忽略，继续算；
         *   每拍 UpdateVelocity → 发布 ChassisCmd_t；MoveToPose 到位 → IDLE。 */
        case MOTION_TASK_RUNNING:
            if (got_new)
            {
                if (!motion_cmd_same_intent(&incoming_cmd, &latched_cmd))
                {
                    MotionSetModeResult_t set_result = motion_set_mode(&incoming_cmd);

                    latched_cmd = incoming_cmd;
                    if (set_result != MOTION_SET_MODE_OK)
                    {
                        /* STOP / 非法 / 设置函数失败：设置函数已负责 Motion_Stop；
                         * 发零速覆盖 chassis_task 缓存的旧速度，显式切回 IDLE。 */
                        motion_publish_body_velocity(0.0f, 0.0f, 0.0f);
                        state = MOTION_TASK_IDLE;
                        break;
                    }
                    /* 新运动指令设置成功：保持 RUNNING，本拍按新模式算 */
                }
            }

            motion_run_step(&state, dt_s);
            break;

        default:
            state = MOTION_TASK_IDLE;
            break;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_TASK_PERIOD_MS));
    }
}

error_code_t MotionControlTask_Init(void)
{
    BaseType_t ok;

    ok = xTaskCreate(motion_control_task_entry, "motion", APP_MOTION_STACK_WORDS, NULL,
                     APP_MOTION_PRIORITY, NULL);
    return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
