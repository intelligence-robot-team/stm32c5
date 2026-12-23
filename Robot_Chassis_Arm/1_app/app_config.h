/**
 ******************************************************************************
 * @file    app_config.h
 * @brief   应用层任务参数（周期、优先级、栈）与 command_task 心跳参数。
 *
 * command_task 从遥控命令环形缓冲区取指令，并分发给 motion_control_task 或
 * chassis_task。它用上位机消息中的 seq 计数变化确认“收到新消息”，超时后同时
 * 发布 STOP 和零速指令。motion/chassis 任务自身不做超时判断。
 ******************************************************************************
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 周期任务参数：chassis / motion / command = 优先级 6 / 5 / 4，栈 384 / 384 / 512 words
 * （configSTACK_DEPTH_TYPE = size_t，单位为 StackType_t） */
#define APP_TASK_PERIOD_MS        5U   /* chassis_task / motion_control_task 周期 */
#define APP_COMMAND_LOOP_MS       5U   /* command_task 轮询环形缓冲区的周期 */
#define APP_CHASSIS_PRIORITY      6U
#define APP_MOTION_PRIORITY       5U
#define APP_COMMAND_PRIORITY      4U
#define APP_CHASSIS_STACK_WORDS   384U
#define APP_MOTION_STACK_WORDS    384U
#define APP_COMMAND_STACK_WORDS   512U

/* command_task 内部计时：连续超过该时间未收到 seq 变化的新消息即判定断连。 */
#define APP_COMMAND_HEARTBEAT_TIMEOUT_MS 300U

/* 发布车体速度命令（g_topic_chassis_cmd）时等待 Topic 发布锁的上限（广播本身零等待） */
#define APP_PUBLISH_LOCK_WAIT_MS  5U

/* 上位机遥控源 FIFO 队列长度（预留；command_task 当前从环形缓冲区读取） */
#define APP_REMOTE_RX_QUEUE_LEN   8U

#endif /* APP_CONFIG_H */
