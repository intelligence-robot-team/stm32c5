/**
 ******************************************************************************
 * @file    chassis_control.c
 * @brief   底盘控制模块实现：绑定 Motor 接口，车体速度逆解后写入电机转速。
 ******************************************************************************
 */

#include "chassis_control.h"
#include "chassis_config.h"
#include "mecanum_kinematics.h"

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

static Motor *s_motors[MECANUM_WHEEL_NUM];
static bool   s_initialized;

static float chassis_control_clamp_rpm(float rpm)
{
    if (rpm > CHASSIS_MAX_MOTOR_RPM)
    {
        return CHASSIS_MAX_MOTOR_RPM;
    }
    if (rpm < -CHASSIS_MAX_MOTOR_RPM)
    {
        return -CHASSIS_MAX_MOTOR_RPM;
    }
    return rpm;
}

static bool chassis_control_dir_sign_valid(void)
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

error_code_t ChassisControl_Init(Motor *const motors[MECANUM_WHEEL_NUM])
{
    uint8_t i;

    if (motors == NULL)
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
        !chassis_control_dir_sign_valid())
    {
        s_initialized = false;
        return ERR_PARAM;
    }

    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        s_motors[i] = motors[i];
    }
    s_initialized = true;
    return ERR_NONE;
}

error_code_t ChassisControl_SetBodyVelocity(const MecanumVelocity_t *velocity)
{
    error_code_t err;
    error_code_t ret = ERR_NONE;
    float wheel_linear[MECANUM_WHEEL_NUM];
    float wheel_rpm[MECANUM_WHEEL_NUM];
    uint8_t i;

    if (velocity == NULL)
    {
        return ERR_PARAM;
    }
    if (!s_initialized)
    {
        return ERR_STATE;
    }

    err = MecanumKinematics_Inverse(&s_geometry, velocity, wheel_linear);
    if (err != ERR_NONE)
    {
        return err;
    }
    err = MecanumKinematics_LinearToRpm(&s_geometry, wheel_linear, wheel_rpm);
    if (err != ERR_NONE)
    {
        return err;
    }

    /* 逐轮方向符号：电机方向反装的轮子在这里翻转目标转速 */
    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        wheel_rpm[i] = chassis_control_clamp_rpm(wheel_rpm[i] * s_wheel_dir_sign[i]);
    }

    /* 四个电机都尝试下发，避免某个失败导致其余保持旧速度 */
    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        err = Motor_SetSpeed(s_motors[i], wheel_rpm[i]);
        if ((err != ERR_NONE) && (ret == ERR_NONE))
        {
            ret = err;
        }
    }
    return ret;
}

error_code_t ChassisControl_SetWheelSpeed(const float motor_rpm[MECANUM_WHEEL_NUM])
{
    error_code_t err;
    error_code_t ret = ERR_NONE;
    uint8_t      i;

    if (motor_rpm == NULL)
    {
        return ERR_PARAM;
    }
    if (!s_initialized)
    {
        return ERR_STATE;
    }

    /* 四轮直控：不下发逆解、不乘方向符号，只按电机轴 RPM 限幅后下发 */
    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        err = Motor_SetSpeed(s_motors[i], chassis_control_clamp_rpm(motor_rpm[i]));
        if ((err != ERR_NONE) && (ret == ERR_NONE))
        {
            ret = err;
        }
    }
    return ret;
}
