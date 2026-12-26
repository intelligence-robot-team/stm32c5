/*!
 * @file    chassis_feedback.c
 * @brief   应用遥测快照双缓冲实现（control_task 单写者 + 临界区拷贝）。
 */

#include "chassis_feedback.h"
#include "FreeRTOS.h"
#include "task.h"

/*================================================= 宏定义 =================================================*/
#define CHASSIS_FEEDBACK_SLOT_COUNT (2U) /*!< 双缓冲槽位数量。 */
#define CHASSIS_FEEDBACK_SLOT_TOGGLE (1U) /*!< 与活动槽索引异或，得到非活动槽索引。 */

/*================================================= 内部静态变量 =================================================*/
static Chassis_Feedback_t s_slots[CHASSIS_FEEDBACK_SLOT_COUNT]; /*!< 双缓冲槽位。 */
static volatile uint8_t s_active_idx = 0U;                      /*!< 当前活动槽索引。 */
static volatile uint32_t s_seq = 0U; /*!< 发布序号，0 表示从未发布过。 */

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 先把快照整块写入非活动槽，再在临界区内切换活动索引并递增序号。
 */
void ChassisFeedback_Publish(const Chassis_Feedback_t *feedback) {
	uint8_t write_idx;

	/* 1：检查输入指针 */
	if (feedback == NULL) {
		return;
	}

	/* 2：临界区内取出非活动槽索引 */
	taskENTER_CRITICAL();
	write_idx = (uint8_t)(s_active_idx ^ CHASSIS_FEEDBACK_SLOT_TOGGLE);
	taskEXIT_CRITICAL();

	/* 3：在临界区外整块拷贝到非活动槽 */
	s_slots[write_idx] = *feedback;

	/* 4：临界区内切换活动槽并递增序号，此后读者读到的就是完整的新快照 */
	taskENTER_CRITICAL();
	s_active_idx = write_idx;
	s_seq++;
	taskEXIT_CRITICAL();
}

/*!
 * @brief 在临界区内拷出活动槽；序号为 0（从未发布）时返回 false。
 */
bool ChassisFeedback_Get_Latest(Chassis_Feedback_t *out_feedback) {
	bool valid = false;

	/* 1：检查输出指针 */
	if (out_feedback == NULL) {
		return false;
	}

	/* 2：临界区内拷出活动槽，序号非 0 才说明有有效快照 */
	taskENTER_CRITICAL();
	if (s_seq != 0U) {
		*out_feedback = s_slots[s_active_idx];
		valid = true;
	}
	taskEXIT_CRITICAL();
	return valid;
}
