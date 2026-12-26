/*!
 * @file    control_task.h
 * @brief   唯一周期控制任务：5 ms 读里程计 → 选模式算速度 → 统一输出 → 请求下一帧。
 */

#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "error_code.h"

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 创建 control_task（5 ms 固定周期，最高应用任务优先级）。
 * @return ERR_NONE 成功；任务创建失败返回 ERR_FAIL。
 */
error_code_m ControlTask_Init(void);

#endif /* CONTROL_TASK_H */
