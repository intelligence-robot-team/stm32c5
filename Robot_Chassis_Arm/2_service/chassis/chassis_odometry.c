/**
 ******************************************************************************
 * @file    chassis_odometry.c
 * @brief   底盘里程计模块实现：电机累计位置 + IMU 航向积分世界系位姿。
 ******************************************************************************
 */

#include "chassis_odometry.h"
#include "chassis_config.h"
#include "mecanum_kinematics.h"
#include "math_utils.h"
#include <math.h>

#define CHASSIS_PI      3.14159265358979323846f
#define CHASSIS_DEG2RAD (CHASSIS_PI / 180.0f)

static const MecanumGeometry_t s_geometry =
{
    .wheel_diameter_mm = CHASSIS_WHEEL_DIAMETER_MM,
    .half_wheelbase_mm = CHASSIS_HALF_WHEELBASE_MM,
    .half_track_mm     = CHASSIS_HALF_TRACK_MM,
};

/* 轮序 L0/L1/R0/R1 对齐 canonical FL/RL/FR/RR */
static const float s_wheel_dir_sign[MECANUM_WHEEL_NUM] =
{
    CHASSIS_WHEEL_DIR_SIGN_L0,
    CHASSIS_WHEEL_DIR_SIGN_L1,
    CHASSIS_WHEEL_DIR_SIGN_R0,
    CHASSIS_WHEEL_DIR_SIGN_R1,
};

typedef struct
{
    Motor        *motors[MECANUM_WHEEL_NUM]; /* 四个电机抽象接口 */
    IMU          *imu;                       /* 陀螺仪抽象接口，yaw 取 z_deg */
    MecanumPose_t pose;                      /* 世界系位姿：x/y mm，yaw deg */
    bool          need_delta_baseline;       /* SetWorldPose 后丢弃下一拍轮子增量 */
    bool          sample_pending;            /* RequestNext 后，下一次 GetPose 允许刷新一次 */
    error_code_t  last_update_err;           /* 最近一次 GetPose 刷新时的读取结果 */
    bool          initialized;
} ChassisOdometry_t;

static ChassisOdometry_t s_odom;

static bool chassis_odometry_dir_sign_valid(void)
{
    uint8_t i;

    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        if ((s_wheel_dir_sign[i] != 1.0f) && (s_wheel_dir_sign[i] != -1.0f))
        {
            return false;
        }
    }
    return true;
}

error_code_t ChassisOdometry_Init(Motor *const motors[MECANUM_WHEEL_NUM], IMU *imu)
{
    uint8_t i;

    if ((motors == NULL) || (imu == NULL))
    {
        return ERR_PARAM;
    }
    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        if (motors[i] == NULL)
        {
            return ERR_PARAM;
        }
    }
    if ((MecanumKinematics_CheckGeometry(&s_geometry) != ERR_NONE) ||
        !chassis_odometry_dir_sign_valid())
    {
        s_odom.initialized = false;
        return ERR_PARAM;
    }

    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        s_odom.motors[i] = motors[i];
    }
    s_odom.imu            = imu;
    s_odom.pose.x_mm      = 0.0f;
    s_odom.pose.y_mm      = 0.0f;
    s_odom.pose.yaw_deg   = 0.0f;
    s_odom.need_delta_baseline = true;
    s_odom.sample_pending = true;
    s_odom.last_update_err = ERR_NONE;
    s_odom.initialized    = true;
    return ERR_NONE;
}

error_code_t ChassisOdometry_SetWorldPose(const MecanumPose_t *pose)
{
    ImuAngle_t   angle;
    error_code_t err;
    float        target_yaw;

    if (pose == NULL)
    {
        return ERR_PARAM;
    }
    if (!s_odom.initialized)
    {
        return ERR_STATE;
    }

    /* 世界航向零点归 IMU：通过 Imu_SetAngle 把当前航向设成目标 yaw；
     * x/y 仍由里程计保存。没有有效 IMU 帧时不能建立航向基准。 */
    err = Imu_GetAngle(s_odom.imu, &angle);
    if (err != ERR_NONE)
    {
        return err;
    }
    target_yaw = Math_WrapDeg180(pose->yaw_deg);
    angle.z_deg = target_yaw;
    err = Imu_SetAngle(s_odom.imu, &angle);
    if (err != ERR_NONE)
    {
        return err;
    }

    s_odom.pose.x_mm       = pose->x_mm;
    s_odom.pose.y_mm       = pose->y_mm;
    s_odom.pose.yaw_deg    = target_yaw;
    s_odom.need_delta_baseline = true; /* 下一次成功 GetPose 刷新丢弃一拍旧轮增量 */
    s_odom.sample_pending  = true; /* 使下一次 GetPose 重新采样 */
    return ERR_NONE;
}

static error_code_t chassis_odometry_update_readings(void)
{
    error_code_t first_err = ERR_NONE;
    error_code_t err;
    float motor_delta_rev[MECANUM_WHEEL_NUM];
    ImuAngle_t imu_angle;
    uint8_t i;

    if (!s_odom.initialized)
    {
        return ERR_STATE;
    }

    /* 1. 读四个电机本周期相对上次的位置增量（Motor 内部已做模 2^32 差分与 int64 累计），
     *    并读 IMU 三轴角度 */
    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        err = Motor_ReadEncoderDelta(s_odom.motors[i], &motor_delta_rev[i]);
        if ((err != ERR_NONE) && (first_err == ERR_NONE))
        {
            first_err = err;
        }
    }
    if (first_err == ERR_NONE)
    {
        err = Imu_GetAngle(s_odom.imu, &imu_angle);
        if (err != ERR_NONE)
        {
            first_err = err;
        }
    }

    if (first_err != ERR_NONE)
    {
        return first_err;
    }

    /* 2. 首次成功（Init 或 SetWorldPose 之后）：世界航向直接取 IMU 输出；
     *    本周期电机增量被消费但不计入位姿（作为新起点）。不再维护 yaw_offset_deg。 */
    if (s_odom.need_delta_baseline)
    {
        s_odom.pose.yaw_deg = imu_angle.z_deg;
        s_odom.need_delta_baseline = false;
        return ERR_NONE;
    }

    /* 3. 当前世界系航向直接取 IMU 的 z 轴（IMU 已负责零点与 wrap）；
     *    仅用最短角差求旋转积分的中点航向。 */
    float world_yaw_deg = imu_angle.z_deg;
    float dyaw_deg      = Math_WrapDeg180(world_yaw_deg - s_odom.pose.yaw_deg);
    float yaw_mid_rad   = (s_odom.pose.yaw_deg + 0.5f * dyaw_deg) * CHASSIS_DEG2RAD;

    /* 4. 电机增量 rev → 各轮位移增量 mm（乘方向符号）→ 车体系位移增量 dvx/dvy */
    float mm_per_rev = CHASSIS_PI * s_geometry.wheel_diameter_mm;
    float wheel_delta_mm[MECANUM_WHEEL_NUM];
    MecanumVelocity_t body_delta; /* 这里复用同一线性映射，vx/vy 字段是位移 mm，wz 不用 */

    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        wheel_delta_mm[i] = motor_delta_rev[i] * s_wheel_dir_sign[i] * mm_per_rev;
    }

    err = MecanumKinematics_Forward(&s_geometry, wheel_delta_mm, &body_delta);
    if (err != ERR_NONE)
    {
        return err;
    }

    /* 5. 把车体系位移按中点航向旋转到世界系，并更新世界系航向为 IMU 当前航向 */
    {
        float c = cosf(yaw_mid_rad);
        float s = sinf(yaw_mid_rad);

        s_odom.pose.x_mm += body_delta.vx_mm_s * c - body_delta.vy_mm_s * s;
        s_odom.pose.y_mm += body_delta.vx_mm_s * s + body_delta.vy_mm_s * c;
        s_odom.pose.yaw_deg = world_yaw_deg;
    }
    return ERR_NONE;
}

error_code_t ChassisOdometry_RequestNext(void)
{
    error_code_t first_err = ERR_NONE;
    error_code_t err;
    uint8_t      i;

    if (!s_odom.initialized)
    {
        return ERR_STATE;
    }

    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        err = Motor_RequestPosition(s_odom.motors[i]);
        if ((err != ERR_NONE) && (first_err == ERR_NONE))
        {
            first_err = err;
        }
    }
    s_odom.sample_pending = true;
    return first_err;
}

error_code_t ChassisOdometry_GetPose(MecanumPose_t *pose)
{
    if (pose == NULL)
    {
        return ERR_PARAM;
    }
    if (!s_odom.initialized)
    {
        return ERR_STATE;
    }

    if (s_odom.sample_pending)
    {
        s_odom.last_update_err = chassis_odometry_update_readings();
        s_odom.sample_pending  = false;
    }
    *pose = s_odom.pose;
    return s_odom.last_update_err;
}
