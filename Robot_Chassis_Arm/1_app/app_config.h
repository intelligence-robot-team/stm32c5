/*!
 * @file    app_config.h
 * @brief   应用层任务参数（周期、优先级、栈）与通信心跳参数。
 *
 * 现在只有两个任务：
 *   - command_task：事件驱动，收命令、做计数心跳、回传遥测；
 *   - control_task：5 ms 周期，读里程计、更新控制模式、统一输出速度、请求下一次里程计。
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 任务参数：control / command = 优先级 6 / 4，栈 512 / 512 words
 * （configSTACK_DEPTH_TYPE = size_t，单位为 StackType_t） */
/*================================================= 宏定义 =================================================*/
#define APP_CONTROL_PERIOD_MS (5U)     /*!< control_task 固定控制周期，单位 ms。 */
#define APP_CONTROL_PRIORITY (6U)      /*!< control_task 任务优先级。 */
#define APP_COMMAND_PRIORITY (4U)      /*!< command_task 任务优先级。 */
#define APP_CONTROL_STACK_WORDS (512U) /*!< control_task 任务栈深度，单位 StackType_t。 */
#define APP_COMMAND_STACK_WORDS (512U) /*!< command_task 任务栈深度，单位 StackType_t。 */

/* command_task 内部计时：连续超过该时间未收到 seq 变化的新消息即判定断连。 */
#define APP_COMMAND_HEARTBEAT_TIMEOUT_MS (300U) /*!< 遥控心跳超时，单位 ms。 */

/* command_task 向上位机回传遥测快照的周期（仅用于存在有效快照时）。 */
#define APP_TELEMETRY_PERIOD_MS (20U) /*!< 遥测快照回传周期，单位 ms。 */

/* command_task 发布统一控制命令时等待 Topic 发布锁的上限（广播本身零等待） */
#define APP_PUBLISH_LOCK_WAIT_MS (5U) /*!< 发布锁等待上限，单位 ms。 */

/* 上位机遥控源 FIFO 队列长度（预留；command_task 当前从环形缓冲区读取） */
#define APP_REMOTE_RX_QUEUE_LEN (8U) /*!< 遥控源 FIFO 队列长度。 */

#endif /* APP_CONFIG_H */
