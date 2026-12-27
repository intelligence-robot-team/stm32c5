/*!
 * @file    error_code.h
 * @brief   公共错误码：设备层等对外接口的统一返回值，0 表示成功，负数为失败原因。
 */

#ifndef ERROR_CODE_H
#define ERROR_CODE_H

/*!
 * @brief 全工程统一的接口返回错误码。
 */
typedef enum {
	ERR_NONE = 0,     /*!< 无错误（成功） */
	ERR_FAIL = -1,    /*!< 通用失败（HAL 返回失败等） */
	ERR_PARAM = -2,   /*!< 参数非法 / 空指针 */
	ERR_STATE = -3,   /*!< 对象状态不允许（ops 未绑定、总线未就绪等） */
	ERR_NO_DATA = -4, /*!< 尚无有效数据 */
	ERR_DATA = -5     /*!< 数据非法（帧格式、校验、内容错误或不是目标帧） */
} error_code_m;

#endif /* ERROR_CODE_H */
