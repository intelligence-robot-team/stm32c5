/*!
 * @file    topics.c
 * @brief   项目级 Topic 对象定义与按 ID 查表访问。
 *
 * 所有 Topic 静态存储为文件私有变量，并集中登记在 s_topics 表中；对外只通过
 * Topics_Get() 按 TopicId_m 取地址，新增 Topic 时只需追加枚举与表项。
 */

#include "topics.h"
#include <stddef.h>

/*================================================= 内部静态变量 =================================================*/
/* MotionCmd_t：统一控制命令，command_task → control_task（LATEST ×1）。 */
static PubSubTopic_t s_motion_topic = {0};

/* MecanumPose_t：位姿反馈，control_task → command_task（LATEST ×1）。 */
static PubSubTopic_t s_feedback_topic = {0};

/* Topic 登记表：下标即 TopicId_m，元素顺序必须与枚举严格一致。 */
static PubSubTopic_t *const s_topics[TOPIC_ID_COUNT] = {
    [TOPIC_ID_MOTION_CMD] = &s_motion_topic,
    [TOPIC_ID_FEEDBACK] = &s_feedback_topic,
};

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 按 Topic 标识查表返回对应地址，越界返回 NULL。
 */
PubSubTopic_t *Topics_Get(TopicId_m id) {
	/* 1：边界校验：枚举值可能为负或被强转成大数，先用有符号比较再转无符号下标 */
	if (((int)id < 0) || ((int)id >= (int)TOPIC_ID_COUNT)) {
		return NULL;
	}

	/* 2：按枚举作下标返回对应 Topic */
	return s_topics[id];
}
