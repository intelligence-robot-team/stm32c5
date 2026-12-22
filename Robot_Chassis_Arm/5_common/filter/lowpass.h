/**
 ******************************************************************************
 * @file    lowpass.h
 * @brief   通用一阶/二阶低通滤波器（与硬件无关，浮点）。
 *
 * 一阶：y[n] = y[n-1] + alpha * (x[n] - y[n-1])，
 *       alpha = dt / (RC + dt)，RC = 1 / (2*pi*cutoff_hz)。
 * 二阶：双线性变换的 Butterworth 二阶低通（Q = 1/sqrt(2)），Direct Form I。
 * 截止频率 cutoff_hz、采样周期 dt_s（秒）在 Init 时固定；Init 校验
 * 0 < cutoff_hz < 1/(2*dt_s)。首次 Update 直接用输入初始化状态，避免零初值冲击。
 ******************************************************************************
 */

#ifndef LOWPASS_H
#define LOWPASS_H

#include <stdbool.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float alpha;       /* 一阶平滑系数 (0,1) */
    float output;      /* y[n-1] */
    bool  initialized; /* 是否已有输出，首次 Update 直接采用输入 */
} LowPass1;

typedef struct
{
    float b0, b1, b2;  /* 分子系数（a0 已归一化为 1） */
    float a1, a2;      /* 分母反馈系数 */
    float x1, x2;      /* x[n-1], x[n-2] */
    float y1, y2;      /* y[n-1], y[n-2] */
    bool  initialized;
} LowPass2;

/* 一阶低通初始化：cutoff_hz 截止频率，dt_s 采样周期（秒）。 */
error_code_t LowPass1_Init(LowPass1 *lp, float cutoff_hz, float dt_s);
/* 用 value 预置输出（视为已初始化）。 */
void LowPass1_Reset(LowPass1 *lp, float value);
/* 输入一个采样，返回滤波输出；NULL/非有限输入返回当前输出。 */
float LowPass1_Update(LowPass1 *lp, float input);

/* 二阶 Butterworth 低通初始化：Q=1/sqrt(2)，双线性变换。 */
error_code_t LowPass2_Init(LowPass2 *lp, float cutoff_hz, float dt_s);
/* 用 value 预置 x1/x2/y1/y2（视为已初始化，直流稳态）。 */
void LowPass2_Reset(LowPass2 *lp, float value);
/* 输入一个采样，返回滤波输出；NULL/非有限输入返回当前输出。 */
float LowPass2_Update(LowPass2 *lp, float input);

#ifdef __cplusplus
}
#endif

#endif /* LOWPASS_H */
