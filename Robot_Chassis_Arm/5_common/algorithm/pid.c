/**
 ******************************************************************************
 * @file    pid.c
 * @brief   通用 PID 控制器实现：位置式 + 输出限幅 + 饱和冻结积分。
 ******************************************************************************
 */

#include "pid.h"

error_code_t Pid_Init(PidController_t *pid, float kp, float ki, float kd,
                      float out_min, float out_max)
{
    if (pid == NULL)
    {
        return ERR_PARAM;
    }
    if (!(out_min < out_max))
    {
        return ERR_PARAM;
    }

    pid->kp     = kp;
    pid->ki     = ki;
    pid->kd     = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    Pid_Reset(pid);
    return ERR_NONE;
}

void Pid_Reset(PidController_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev2_error = 0.0f;
    pid->output     = 0.0f;
    pid->has_prev   = false;
}

float Pid_UpdatePosition(PidController_t *pid, float error, float dt_s)
{
    float p;
    float d = 0.0f;
    float integral_new;
    float out;

    if ((pid == NULL) || !(dt_s > 0.0f))
    {
        return 0.0f;
    }

    p = pid->kp * error;
    if (pid->has_prev)
    {
        d = pid->kd * (error - pid->prev_error) / dt_s;
    }

    integral_new = pid->integral + error * dt_s;
    out          = p + pid->ki * integral_new + d;

    if (out > pid->out_max)
    {
        out          = pid->out_max;
        integral_new = pid->integral; /* 饱和时冻结积分，防止积分饱和 */
    }
    else if (out < pid->out_min)
    {
        out          = pid->out_min;
        integral_new = pid->integral;
    }

    pid->integral   = integral_new;
    pid->prev_error = error;
    pid->has_prev   = true;
    return out;
}

float Pid_UpdateIncremental(PidController_t *pid, float error, float dt_s)
{
    float delta;
    float next;
    bool  saturated_same_dir;

    if ((pid == NULL) || !(dt_s > 0.0f))
    {
        return 0.0f;
    }

    if (!pid->has_prev)
    {
        /* 首次调用：没有历史误差，P 项直接落到首拍，D 项为 0 */
        pid->prev_error  = error;
        pid->prev2_error = error;
        pid->has_prev    = true;
        delta = pid->kp * error + pid->ki * error * dt_s;
    }
    else
    {
        float d_error  = error - pid->prev_error;
        float dd_error = error - 2.0f * pid->prev_error + pid->prev2_error;

        delta = pid->kp * d_error + pid->kd * dd_error / dt_s;

        /* 已经顶在限幅边界、误差仍往同方向推时，本次不累加积分项 */
        saturated_same_dir = ((pid->output >= pid->out_max) && (error > 0.0f)) ||
                             ((pid->output <= pid->out_min) && (error < 0.0f));
        if (!saturated_same_dir)
        {
            delta += pid->ki * error * dt_s;
        }

        pid->prev2_error = pid->prev_error;
        pid->prev_error  = error;
    }

    next = pid->output + delta;
    if (next > pid->out_max)
    {
        next = pid->out_max;
    }
    else if (next < pid->out_min)
    {
        next = pid->out_min;
    }
    pid->output = next;
    return pid->output;
}
