/**
 ******************************************************************************
 * @file    command_task.c
 * @brief   命令任务：事件驱动，收命令、做计数心跳、转换控制命令并回传位姿。
 *
 * 只做通信与控制意图翻译，不写电机：
 *   - FDCAN1 RX 中断把 CanFrame 写入 Can 槽位后调 CommandTask_NotifyFromIsr()；
 *     本任务从 ulTaskNotifyTake() 立即醒来，直接 while (HostLink_Read(...)) 取完原始帧，
 *     按上位机协议直接解析并填充 MotionCmd_t；
 *   - 只有帧内 seq 变化才刷新心跳；超过 APP_COMMAND_HEARTBEAT_TIMEOUT_MS 没变化就
 *     发布一条 MotionCmd_t(STOP)；
 *   - 解析出的 MotionCmd_t 与上一条已发布命令不同时才发布：
 *       mode 0 / 非法 → MOTION_CMD_STOP
 *       mode 1/2/3   → 对应运动闭环模式
 *       mode 4       → MOTION_CMD_BODY_VELOCITY（车体系速度直通）
 *     同一指令的周期心跳不重复发布，control_task 收到一条就执行一次；
 *   - 每个 APP_TELEMETRY_PERIOD_MS 从 PubSub 取最新 MecanumPose_t 位姿，
 *     按暂定上行帧格式直接 HostLink_Write 给上位机。
 *
 * 线程关系：command_task 是统一控制命令 Topic 的唯一生产者、位姿反馈 Topic 的唯一
 * 消费者；control_task 是命令唯一消费者、位姿唯一生产者，也是唯一电机输出者。
 ******************************************************************************
 */

#include "command_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "time_service.h"
#include "motion_cmd.h"
#include "topics.h"
#include "pubsub.h"
#include "host_link.h"
#include "device_handles.h"
#include <stdbool.h>
#include <string.h>

/* 上行反馈帧（暂定，Q-4 物理协议确定后可调整）：标准帧 ID 0x101，8 字节小端：
 *   [0..1] x_mm (int16)   [2..3] y_mm (int16)
 *   [4..5] yaw (0.01°, int16)   [6..7] 保留 0 */
#define COMMAND_FEEDBACK_CAN_ID 0x101U
#define COMMAND_FEEDBACK_YAW_LSB_PER_DEG 100.0f

static TaskHandle_t s_command_task_handle = NULL;
static HostLink    *s_host_link = NULL;

/* command_task 自己的位姿反馈订阅者与队列存储（任务入口注册进 g_feedback_topic）。 */
static Subscriber_t s_feedback_sub;
static _Alignas(8) uint8_t s_feedback_buf[sizeof(MecanumPose_t)];

/* 供 BSP 的 FDCAN1 RX 中断调用：只发任务通知，不解析、不分发。
 * （PC 仿真里由 bsp_callbacks.c 的 Bsp_OnHostCanRxFrame 在 Can_PushRxFrame 之后调用。） */
void CommandTask_NotifyFromIsr(void)
{
    if (s_command_task_handle != NULL)
    {
        vTaskNotifyGiveFromISR(s_command_task_handle, NULL);
    }
}

/* 上位机下行帧（暂定，Q-1 / Q-4 物理协议确定后可调整）：8 字节小端
 *   [0] mode  [1] seq  [2..3] A  [4..5] B  [6..7] C
 * 直接解析成统一 MotionCmd_t；seq 单独返回，只用于通信心跳计数。
 * 非法 mode 按安全侧映射为 STOP。整个结构体先清零，便于按内容比较。 */
#define COMMAND_REMOTE_YAW_DEG_PER_LSB  0.1f   /* mode 1/2 的 C：0.1°/LSB */
#define COMMAND_REMOTE_WZ_RAD_S_PER_LSB 0.001f /* mode 3/4 的 C：0.001 rad/s/LSB */

static bool command_parse_remote_frame(const CanFrame *frame, MotionCmd_t *cmd,
                                       uint8_t *seq)
{
    uint8_t mode;
    int16_t a;
    int16_t b;
    int16_t c;

    if ((frame == NULL) || (cmd == NULL) || (seq == NULL) || (frame->len < 8U))
    {
        return false;
    }
    mode  = frame->data[0];
    *seq  = frame->data[1];
    a     = (int16_t)((uint16_t)frame->data[2] | ((uint16_t)frame->data[3] << 8));
    b     = (int16_t)((uint16_t)frame->data[4] | ((uint16_t)frame->data[5] << 8));
    c     = (int16_t)((uint16_t)frame->data[6] | ((uint16_t)frame->data[7] << 8));

    memset(cmd, 0, sizeof(*cmd));
    switch (mode)
    {
    case 1U:
        cmd->type           = MOTION_CMD_MOVE_TO_POSE;
        cmd->u.pose.x_mm    = (float)a;
        cmd->u.pose.y_mm    = (float)b;
        cmd->u.pose.yaw_deg = (float)c * COMMAND_REMOTE_YAW_DEG_PER_LSB;
        break;

    case 2U:
        cmd->type                  = MOTION_CMD_HEADING_SPEED;
        cmd->u.heading.vx_mm_s     = (float)a;
        cmd->u.heading.vy_mm_s     = (float)b;
        cmd->u.heading.heading_deg = (float)c * COMMAND_REMOTE_YAW_DEG_PER_LSB;
        break;

    case 3U:
        cmd->type                     = MOTION_CMD_WORLD_VELOCITY;
        cmd->u.world_velocity.vx_mm_s = (float)a;
        cmd->u.world_velocity.vy_mm_s = (float)b;
        cmd->u.world_velocity.wz_rad_s =
            (float)c * COMMAND_REMOTE_WZ_RAD_S_PER_LSB;
        break;

    case 4U:
        cmd->type                    = MOTION_CMD_BODY_VELOCITY;
        cmd->u.body_velocity.vx_mm_s = (float)a;
        cmd->u.body_velocity.vy_mm_s = (float)b;
        cmd->u.body_velocity.wz_rad_s =
            (float)c * COMMAND_REMOTE_WZ_RAD_S_PER_LSB;
        break;

    case 0U:
    default:
        cmd->type = MOTION_CMD_STOP;
        break;
    }
    return true;
}

static int16_t command_quantize_i16(float value)
{
    if (value > 32767.0f)
    {
        value = 32767.0f;
    }
    else if (value < -32768.0f)
    {
        value = -32768.0f;
    }
    return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

/* 把 control_task 传出的位姿按暂定上行帧格式写回上位机。 */
static void command_send_feedback(HostLink *link, const MecanumPose_t *pose)
{
    CanFrame frame;
    int16_t  x_mm;
    int16_t  y_mm;
    int16_t  yaw;

    if ((link == NULL) || (pose == NULL))
    {
        return;
    }
    x_mm = command_quantize_i16(pose->x_mm);
    y_mm = command_quantize_i16(pose->y_mm);
    yaw  = command_quantize_i16(pose->yaw_deg * COMMAND_FEEDBACK_YAW_LSB_PER_DEG);

    frame.id       = COMMAND_FEEDBACK_CAN_ID;
    frame.extended = 0U;
    frame.len      = 8U;
    memset(frame.data, 0, sizeof(frame.data));
    frame.data[0] = (uint8_t)((uint16_t)x_mm & 0xFFU);
    frame.data[1] = (uint8_t)(((uint16_t)x_mm >> 8) & 0xFFU);
    frame.data[2] = (uint8_t)((uint16_t)y_mm & 0xFFU);
    frame.data[3] = (uint8_t)(((uint16_t)y_mm >> 8) & 0xFFU);
    frame.data[4] = (uint8_t)((uint16_t)yaw & 0xFFU);
    frame.data[5] = (uint8_t)(((uint16_t)yaw >> 8) & 0xFFU);
    HostLink_Write(link, &frame);
}

static void command_task_entry(void *arg)
{
    uint32_t    last_tx_ms = Time_NowMs();
    uint32_t    last_rx_ms = 0U;
    uint8_t     last_seq   = 0U;
    bool        have_seq   = false;
    bool        connected  = false;
    MotionCmd_t last_cmd   = {.type = MOTION_CMD_STOP};

    if (PubSub_Subscribe(&g_feedback_topic, &s_feedback_sub,
                         1U, PUBSUB_LATEST,
                         s_feedback_buf, sizeof(s_feedback_buf)) != PUBSUB_OK)
    {
        vTaskDelete(NULL);
        return;
    }

    /* 上电先发一次 STOP，control_task 从默认 STOP 状态开始，收到后仍输出零速。 */
    PubSub_Publish(&g_motion_topic, &last_cmd,
                   pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));

    for (;;)
    {
        uint32_t now_ms = Time_NowMs();
        CanFrame frame;

        while (HostLink_Read(s_host_link, &frame) == ERR_NONE)
        {
            MotionCmd_t cmd;
            uint8_t     seq;

            if (!command_parse_remote_frame(&frame, &cmd, &seq))
            {
                continue;
            }
            if (have_seq && (seq == last_seq))
            {
                continue; /* 计数没变：不是新消息，不刷新心跳、不重复转发 */
            }

            have_seq   = true;
            connected  = true;
            last_seq   = seq;
            last_rx_ms = now_ms;
            if (memcmp(&cmd, &last_cmd, sizeof(cmd)) != 0)
            {
                PubSub_Publish(&g_motion_topic, &cmd,
                               pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));
                last_cmd = cmd;
            }
        }

        now_ms = Time_NowMs();
        if (connected &&
            ((uint32_t)(now_ms - last_rx_ms) > APP_COMMAND_HEARTBEAT_TIMEOUT_MS))
        {
            connected = false;
            last_cmd  = (MotionCmd_t){.type = MOTION_CMD_STOP};
            PubSub_Publish(&g_motion_topic, &last_cmd,
                           pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));
        }

        if ((uint32_t)(now_ms - last_tx_ms) >= APP_TELEMETRY_PERIOD_MS)
        {
            MecanumPose_t pose;

            if (PubSub_Receive(&s_feedback_sub, &pose, 0U) == PUBSUB_OK)
            {
                command_send_feedback(s_host_link, &pose);
            }
            last_tx_ms = now_ms;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_TELEMETRY_PERIOD_MS));
    }
}

error_code_t CommandTask_Init(HostLink *host)
{
    BaseType_t ok;

    if (host == NULL)
    {
        return ERR_PARAM;
    }
    s_host_link = host;

    /* 命令 Topic 由生产者 command_task 在 Init 中初始化；仿真复位先 deinit 清理旧锁与
     * 订阅表（Subscriber 的 queue），任务入口再重新 Subscribe。 */
    PubSub_TopicDeinit(&g_motion_topic);
    if (PubSub_TopicInit(&g_motion_topic, sizeof(MotionCmd_t)) != PUBSUB_OK)
    {
        return ERR_FAIL;
    }

    ok = xTaskCreate(command_task_entry, "command", APP_COMMAND_STACK_WORDS, NULL,
                     APP_COMMAND_PRIORITY, &s_command_task_handle);
    if (ok != pdPASS)
    {
        return ERR_FAIL;
    }
    g_host_rx_notify = CommandTask_NotifyFromIsr;
    return ERR_NONE;
}
