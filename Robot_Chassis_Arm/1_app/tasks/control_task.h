/*!
 * @file    control_task.h
 * @brief   唯一周期控制任务：读里程计、消费统一命令、算速度、唯一出口发速度。
 */

#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化反馈 Topic 并创建控制任务（固定周期，高优先级）。
 * @return ERR_NONE 创建成功；Topic 初始化或任务创建失败返回 ERR_FAIL。
 */
error_code_m ControlTask_Init(void);

/*!
 * @brief 读取最近一拍电机速度下发的错误码；成功下发时为 ERR_NONE。
 * @return 最近一次 ChassisControl_Set_Body_Velocity() 的结果，仿真遥测也会转发该错误。
 */
error_code_m ControlTask_Get_Last_Output_Error(void);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_TASK_H */
