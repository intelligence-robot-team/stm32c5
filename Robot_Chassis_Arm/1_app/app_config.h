/**
 ******************************************************************************
 * @file    app_config.h
 * @brief   应用层任务参数（周期、优先级、栈）。
 *
 * 原 command_task（通讯/控制权仲裁/断链停车）已移除，通讯由队友的 CLI 方案负责。
 * 消费任务持续执行收到的最后一条命令，不做超时判断；显式停止由 STOP 命令触发。
 ******************************************************************************
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 周期任务参数：chassis / motion = 优先级 6 / 5，栈 384 / 384 words
 * （configSTACK_DEPTH_TYPE = size_t，单位为 StackType_t） */
#define APP_TASK_PERIOD_MS        5U   /* chassis_task / motion_control_task 周期 */
#define APP_CHASSIS_PRIORITY      6U
#define APP_MOTION_PRIORITY       5U
#define APP_CHASSIS_STACK_WORDS   384U
#define APP_MOTION_STACK_WORDS    384U

/* 发布车体速度命令（g_topic_chassis_cmd）时等待 Topic 发布锁的上限（广播本身零等待） */
#define APP_PUBLISH_LOCK_WAIT_MS  5U

/* 上位机遥控源 FIFO 队列长度（预留；原 command_task 已移除，当前没有消费者） */
#define APP_REMOTE_RX_QUEUE_LEN   8U

#endif /* APP_CONFIG_H */
