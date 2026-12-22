/**
 ******************************************************************************
 * @file    kalman.h
 * @brief   通用一维角度 + 陀螺零偏卡尔曼滤波（与具体硬件、单位无关）。
 *
 * 状态为 [angle, gyro_bias]：
 *   - 预测：用去偏后的 gyro_rate 积分角度；
 *   - 观测：acc_angle（例如加速度计解算出的角度）。
 * acc_angle 与 gyro_rate 必须在同一角度单位下（deg 或 rad 均可），
 * gyro_rate 的时间单位与 dt_s 一致（通常 deg/s、s）。
 ******************************************************************************
 */

#ifndef KALMAN_H
#define KALMAN_H

#include <stdbool.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float angle;       /* 当前融合角度（与 acc/gyro 同一角度单位） */
    float bias;        /* 陀螺仪零偏估计（与 gyro 相同的单位） */
    float rate;        /* 去偏后的角速度 */
    float p[2][2];     /* 估计误差协方差矩阵 */
    float q_angle;     /* 角度过程噪声方差 */
    float q_bias;      /* 陀螺仪零偏过程噪声方差 */
    float r_measure;   /* 角度测量噪声方差 */
    float k[2];        /* 卡尔曼增益 */
    bool  initialized; /* 是否已成功 Kalman_Init 过 */
} Kalman;

/* 校验噪声参数（q>=0，r>0），设置噪声并复位角度/协方差状态。 */
error_code_t Kalman_Init(Kalman *kf, float q_angle, float q_bias, float r_measure);

/*
 * 执行一次预测 + 校正，返回融合后的 angle。
 * acc_angle/gyro_rate 非有限值或 dt_s<=0 时忽略本次调用、返回当前 angle，不改状态。
 * kf 为 NULL 或尚未 Init 时返回 0（NULL）或当前 angle（未初始化）。
 */
float Kalman_Update(Kalman *kf, float acc_angle, float gyro_rate, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* KALMAN_H */
