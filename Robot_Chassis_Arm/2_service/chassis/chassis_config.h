/*!
 * @file    chassis_config.h
 * @brief   底盘编译期参数：轮径、半轴距/半轮距、逐轮方向符号与电机转速限幅。
 *
 * 控制模块（chassis_control）与里程计模块（chassis_odometry）共用。
 * 轮序固定（与 g_motor[] 顺序一致）：
 *   0 = L0 左前 FL，1 = L1 左后 RL，2 = R0 右前 FR，3 = R1 右后 RR
 *
 * 说明：以下宏均可用编译选项 -D 覆盖（供 PC 端软件在环仿真按配置文件重建
 *      DLL 时注入不同几何/方向符号），未覆盖时保持原默认值，不影响 STM32 构建。
 */

#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/*================================================= 宏定义 =================================================*/
#ifndef CHASSIS_WHEEL_DIAMETER_MM
#define CHASSIS_WHEEL_DIAMETER_MM (77.0f) /*!< 轮径，单位 mm（已确认 77 mm）。 */
#endif

/* TODO: 半轴距 L / 半轮距 W 待底盘结构确认，当前为占位值，确认后替换 */
#ifndef CHASSIS_HALF_WHEELBASE_MM
#define CHASSIS_HALF_WHEELBASE_MM (50.0f) /*!< 半轴距 L，单位 mm。 */
#endif
#ifndef CHASSIS_HALF_TRACK_MM
#define CHASSIS_HALF_TRACK_MM (50.0f) /*!< 半轮距 W，单位 mm。 */
#endif

/* 逐轮方向符号：电机正转与轮子前进方向一致为 +1，反之为 -1；暂定全 +1，待台架确认 */
#ifndef CHASSIS_WHEEL_DIR_SIGN_L0
#define CHASSIS_WHEEL_DIR_SIGN_L0 (1.0f) /*!< L0 左前轮方向符号。 */
#endif
#ifndef CHASSIS_WHEEL_DIR_SIGN_L1
#define CHASSIS_WHEEL_DIR_SIGN_L1 (1.0f) /*!< L1 左后轮方向符号。 */
#endif
#ifndef CHASSIS_WHEEL_DIR_SIGN_R0
#define CHASSIS_WHEEL_DIR_SIGN_R0 (1.0f) /*!< R0 右前轮方向符号。 */
#endif
#ifndef CHASSIS_WHEEL_DIR_SIGN_R1
#define CHASSIS_WHEEL_DIR_SIGN_R1 (1.0f) /*!< R1 右后轮方向符号。 */
#endif

/* 电机轴目标转速限幅（RPM）：暂按驱动器手册较保守上限，待台架确认（V-2） */
#ifndef CHASSIS_MAX_MOTOR_RPM
#define CHASSIS_MAX_MOTOR_RPM (3000.0f) /*!< 电机轴目标转速绝对值上限，单位 RPM。 */
#endif

#endif /* CHASSIS_CONFIG_H */
