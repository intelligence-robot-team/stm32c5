/*!
 * @file    topics.h
 * @brief   项目级 Topic 访问接口：按枚举 ID 取得对应 Topic 的地址。
 *
 * Topic 对象本身定义在 topics.c 内，为文件私有的 static 变量；对外只暴露
 * 一个按 ID 查表的访问函数，避免在头文件中定义变量导致多个编译单元重复定义。
 *
 * Topic 由发布它的任务在 Init 中调用 PubSub_Topic_Init() 初始化；Subscriber 由
 * 使用它的任务自行创建对象并调用 PubSub_Subscribe() 注册。调用方拿到 Topic
 * 地址后，直接调用通用 PubSub_Publish() / PubSub_Receive()。
 */

#ifndef TOPICS_H
#define TOPICS_H

#include "pubsub.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 项目级 Topic 的标识；新增 Topic 时在枚举末尾追加，并同步 topics.c 的查表。
 */
typedef enum {
	TOPIC_ID_MOTION_CMD = 0, /*!< MotionCmd_t：统一控制命令，command_task → control_task。 */
	TOPIC_ID_FEEDBACK = 1, /*!< MecanumPose_t：位姿反馈，control_task → command_task。 */
	TOPIC_ID_COUNT = 2 /*!< Topic 总数（必须始终位于末尾，仅用于边界校验）。 */
} TopicId_m;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 按 Topic 标识取得对应的 Topic 地址。
 * @param id Topic 标识，取值见 TopicId_m。
 * @return 对应的 Topic 对象地址；id 越界或非法时返回 NULL。
 *         返回的是静态存储，生命周期覆盖整个运行期。
 */
PubSubTopic_t *Topics_Get(TopicId_m id);

#ifdef __cplusplus
}
#endif

#endif /* TOPICS_H */
