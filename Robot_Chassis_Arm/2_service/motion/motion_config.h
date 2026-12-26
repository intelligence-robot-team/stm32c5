/*!
 * @file    motion_config.h
 * @brief   运动控制服务参数：PID 增益、输出限幅、到位容差与 MoveToPose 参考轨迹参数。
 *
 * 单位约定：
 *   X/Y 位置环：输入误差 mm，输出世界系速度 mm/s
 *   角度环    ：输入误差 deg，输出角速度 deg/s（下发前转 rad/s）
 * TODO: 以下增益与限幅均为初始占位值，需台架整定。
 */

#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

/*================================================= 宏定义 =================================================*/
/* 世界 X 轴位置环 PID 增益（mm -> mm/s） */
#define MOTION_PID_X_KP (1.5f) /*!< X 位置环比例增益。 */
#define MOTION_PID_X_KI (0.0f) /*!< X 位置环积分增益。 */
#define MOTION_PID_X_KD (0.0f) /*!< X 位置环微分增益。 */

/* 世界 Y 轴位置环 PID 增益（mm -> mm/s） */
#define MOTION_PID_Y_KP (1.5f) /*!< Y 位置环比例增益。 */
#define MOTION_PID_Y_KI (0.0f) /*!< Y 位置环积分增益。 */
#define MOTION_PID_Y_KD (0.0f) /*!< Y 位置环微分增益。 */

/* 角度环 PID 增益（deg -> deg/s） */
#define MOTION_PID_YAW_KP (2.0f) /*!< 航向环比例增益。 */
#define MOTION_PID_YAW_KI (0.0f) /*!< 航向环积分增益。 */
#define MOTION_PID_YAW_KD (0.0f) /*!< 航向环微分增益。 */

/* 输出限幅 */
#define MOTION_MAX_LINEAR_MM_S (500.0f)   /*!< 车体线速度矢量最大模长，单位 mm/s。 */
#define MOTION_MAX_ANGULAR_DEG_S (120.0f) /*!< 角速度限幅，单位 deg/s。 */

/* 到位容差（仅 MOVE_TO_POSE 使用） */
#define MOTION_POS_TOLERANCE_MM (5.0f)  /*!< 位置到位容差，单位 mm。 */
#define MOTION_YAW_TOLERANCE_DEG (2.0f) /*!< 航向到位容差，单位 deg。 */

/* ---------------------------------------------------------------------------
 * MOVE_TO_POSE 参考轨迹（梯形速度剖面）+ 前馈 + 参考跟踪反馈
 *
 * 参考轨迹：世界系起点到目标点的直线（平移）与航向（角度）各自按梯形速度剖面
 * 从静止加速/匀速/减速到 0；前馈速度 = 参考轨迹速度。
 * 反馈：误差 = 参考位姿（梯形轨迹此刻的期望位姿） − 里程计实际位姿，
 *       乘以小增益得到速度修正量，叠加在前馈上，用于修正打滑/模型误差，
 *       轨迹结束后继续用它把残余误差收进到位容差。
 * 初值偏保守（a_max≈0.05g），台架整定时可逐步放宽；位移/旋转同时受限，
 * 避免位置环直接输出大速度阶跃导致轮子起步打滑。
 * ------------------------------------------------------------------------- */
/* 平移剖面：最大线速度 mm/s，最大线加速度 mm/s^2 */
#define MOTION_TRAJ_MAX_LINEAR_MM_S (350.0f) /*!< 参考轨迹最大线速度，单位 mm/s。 */
#define MOTION_TRAJ_MAX_LIN_ACCEL_MM_S2 (500.0f) /*!< 参考轨迹最大线加速度，单位 mm/s^2。 */

/* 航向剖面：最大角速度 deg/s，最大角加速度 deg/s^2 */
#define MOTION_TRAJ_MAX_ANGULAR_DEG_S (90.0f) /*!< 参考轨迹最大角速度，单位 deg/s。 */
#define MOTION_TRAJ_MAX_ANG_ACCEL_DEG_S2 (120.0f) /*!< 参考轨迹最大角加速度，单位 deg/s^2。 */

/* 速度环一阶惯性前馈补偿时间常数（s）：前馈速度 = v_ref + tau_lag * dv_ref/dt，
 * 抵消电机速度环滞后，减速时不过冲；按实测电机响应调整，设 0 关闭该项。 */
#define MOTION_TRAJ_LAG_COMP_S (0.05f) /*!< 速度环滞后前馈补偿时间常数，单位 s；0 表示关闭。 */

/* 参考跟踪反馈增益：误差 mm -> mm/s；误差 deg -> deg/s（单位 1/s） */
#define MOTION_TRAJ_POS_FB_KP (2.5f) /*!< 位置参考跟踪反馈增益，单位 1/s。 */
#define MOTION_TRAJ_YAW_FB_KP (2.0f) /*!< 航向参考跟踪反馈增益，单位 1/s。 */

/* 反馈修正量限幅：主体运动由前馈决定，反馈只做小幅纠偏 */
#define MOTION_TRAJ_POS_CORR_MAX_MM_S (150.0f) /*!< 位置反馈修正量上限，单位 mm/s。 */
#define MOTION_TRAJ_YAW_CORR_MAX_DEG_S (45.0f) /*!< 航向反馈修正量上限，单位 deg/s。 */

#endif /* MOTION_CONFIG_H */
