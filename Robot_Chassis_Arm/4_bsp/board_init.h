/*!
 * @file    board_init.h
 * @brief   D08.27 真机 BSP：板级组合根入口。
 */

#ifndef BOARD_INIT_H
#define BOARD_INIT_H

#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 创建设备实例、注入 CubeMX 句柄并初始化 Device/Service。
 *        成功后调用 App_Init。
 * @return ERR_NONE 成功；任一设备初始化失败返回 ERR_FAIL。
 */
error_code_m Board_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_INIT_H */
