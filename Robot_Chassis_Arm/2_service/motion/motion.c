/**
 ******************************************************************************
 * @file    motion.c
 * @brief   运动控制服务实现：位姿闭环（梯形参考轨迹前馈 + 参考跟踪反馈）、
 *          航向+前向速度、世界系速度三种模式。
 ******************************************************************************
 */

#include "motion.h"
#include "motion_config.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include "pid.h"
#include <math.h>
#include <string.h>

#define MOTION_PI      3.14159265358979323846f
#define MOTION_DEG2RAD (MOTION_PI / 180.0f)

/* MOVE_TO_POSE 参考轨迹状态：确定性梯形剖面（平移 + 航向各自独立受限） */
typedef struct
{
    float start_x_mm;    /* 发起 MoveToPose 时的里程计位置（规划起点） */
    float start_y_mm;
    float dir_x;         /* 平移方向单位向量（世界系） */
    float dir_y;
    float line_len_mm;   /* 起点到目标直线距离 */
    float s_mm;          /* 参考点沿直线已前进距离 [0, line_len] */
    float v_ref_mm_s;    /* 参考线速度（带加速/制动约束） */
    float acc_ref_mm_s2; /* 参考线加速度（用于速度环滞后前馈补偿） */
    float ref_x_mm;      /* 当前参考位置（世界系） */
    float ref_y_mm;
    float yaw_ref_deg;   /* 当前参考航向 */
    float wz_ref_deg_s;  /* 参考角速度 */
    float alpha_ref_deg_s2; /* 参考角加速度（用于速度环滞后前馈补偿） */
    bool  trans_done;    /* 平移剖面结束（参考点 = 目标位置） */
    bool  yaw_done;      /* 航向剖面结束（参考航向 = 目标航向） */
} MotionTraj_t;

typedef struct
{
    MotionMode_t      mode;
    MecanumPose_t     target_pose;  /* MOVE_TO_POSE 目标 */
    float             target_vx;    /* HEADING_SPEED 车体前向速度 mm/s */
    float             target_vy;    /* HEADING_SPEED 车体左向速度 mm/s */
    float             target_yaw;   /* HEADING_SPEED 目标角度 deg */
    MecanumVelocity_t world_velocity; /* WORLD_VELOCITY 目标 */
    PidController_t   pid_x;        /* 保留：原世界 X 位置环（MOVE_TO_POSE 现用 traj） */
    PidController_t   pid_y;        /* 保留：原世界 Y 位置环 */
    PidController_t   pid_yaw;      /* 角度环（HEADING_SPEED 仍使用） */
    MotionTraj_t      traj;         /* MOVE_TO_POSE 参考轨迹 */
    bool              initialized;
} MotionState_t;

static MotionState_t s_motion;

static float motion_wrap_deg(float deg)
{
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }
    while (deg < -180.0f)
    {
        deg += 360.0f;
    }
    return deg;
}

static float motion_clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }
    return value;
}

/* 把世界系速度按当前航向旋转成车体系速度，并把线速度矢量限幅到最大模长 */
static void motion_world_to_body(float vx_world, float vy_world, float yaw_deg,
                                 float *vx_body, float *vy_body)
{
    float yaw_rad = yaw_deg * MOTION_DEG2RAD;
    float c       = cosf(yaw_rad);
    float s       = sinf(yaw_rad);
    float vx      = c * vx_world + s * vy_world;
    float vy      = -s * vx_world + c * vy_world;
    float speed   = sqrtf(vx * vx + vy * vy);

    if (speed > MOTION_MAX_LINEAR_MM_S)
    {
        float scale = MOTION_MAX_LINEAR_MM_S / speed;

        vx *= scale;
        vy *= scale;
    }
    *vx_body = vx;
    *vy_body = vy;
}

static error_code_t motion_send(float vx_body, float vy_body, float wz_rad_s)
{
    MecanumVelocity_t body = {
        .vx_mm_s  = vx_body,
        .vy_mm_s  = vy_body,
        .wz_rad_s = wz_rad_s,
    };

    return ChassisControl_SetBodyVelocity(&body);
}

/* ------------------------------------------------------------------------- */
/* MOVE_TO_POSE 参考轨迹：梯形速度剖面 + 前馈 + 参考跟踪反馈                    */
/* ------------------------------------------------------------------------- */

/* 清零并初始化参考轨迹：从当前里程计位姿出发，走到 s_motion.target_pose */
static void motion_traj_plan(const MecanumPose_t *current)
{
    MotionTraj_t *tr  = &s_motion.traj;
    float         dx  = s_motion.target_pose.x_mm - current->x_mm;
    float         dy  = s_motion.target_pose.y_mm - current->y_mm;
    float         len = sqrtf(dx * dx + dy * dy);
    float         dyaw;

    memset(tr, 0, sizeof(*tr));
    tr->start_x_mm = current->x_mm;
    tr->start_y_mm = current->y_mm;
    tr->ref_x_mm   = current->x_mm;
    tr->ref_y_mm   = current->y_mm;

    if (len > 0.001f)
    {
        tr->line_len_mm = len;
        tr->dir_x       = dx / len;
        tr->dir_y       = dy / len;
        tr->trans_done  = false;
    }
    else
    {
        tr->line_len_mm = 0.0f;
        tr->dir_x       = 0.0f;
        tr->dir_y       = 0.0f;
        tr->trans_done  = true;
    }

    dyaw = motion_wrap_deg(s_motion.target_pose.yaw_deg - current->yaw_deg);
    if (fabsf(dyaw) <= 1e-3f)
    {
        tr->yaw_ref_deg  = s_motion.target_pose.yaw_deg;
        tr->wz_ref_deg_s = 0.0f;
        tr->yaw_done     = true;
    }
    else
    {
        tr->yaw_ref_deg  = motion_wrap_deg(current->yaw_deg);
        tr->wz_ref_deg_s = 0.0f;
        tr->yaw_done     = false;
    }
}

/* 推进平移参考剖面一步：v_ref 受 v_max 与制动距离 sqrt(2*a*rem) 约束，加速度限幅 a*dt */
static void motion_traj_step_translation(MotionTraj_t *tr, float dt_s)
{
    float rem;
    float brake;
    float v_bound;
    float v_step;
    float step;
    float v_old;

    if (tr->trans_done)
    {
        tr->v_ref_mm_s   = 0.0f;
        tr->acc_ref_mm_s2 = 0.0f;
        return;
    }

    rem = tr->line_len_mm - tr->s_mm;
    if (rem <= 0.0f)
    {
        tr->s_mm         = tr->line_len_mm;
        tr->v_ref_mm_s   = 0.0f;
        tr->acc_ref_mm_s2 = 0.0f;
        tr->trans_done   = true;
        tr->ref_x_mm     = s_motion.target_pose.x_mm;
        tr->ref_y_mm     = s_motion.target_pose.y_mm;
        return;
    }

    brake   = sqrtf(2.0f * MOTION_TRAJ_MAX_LIN_ACCEL_MM_S2 * rem);
    v_bound = (brake < MOTION_TRAJ_MAX_LINEAR_MM_S) ? brake : MOTION_TRAJ_MAX_LINEAR_MM_S;
    v_step  = MOTION_TRAJ_MAX_LIN_ACCEL_MM_S2 * dt_s;
    v_old   = tr->v_ref_mm_s;
    tr->v_ref_mm_s += motion_clamp(v_bound - tr->v_ref_mm_s, -v_step, v_step);
    if (tr->v_ref_mm_s < 0.0f)
    {
        tr->v_ref_mm_s = 0.0f;
    }
    tr->acc_ref_mm_s2 = (tr->v_ref_mm_s - v_old) / dt_s;

    step = tr->v_ref_mm_s * dt_s;
    if (step >= (rem - 1e-3f))
    {
        /* 到达参考终点：吸附到目标并结束平移剖面（结束时不再施加惯性补偿） */
        tr->s_mm          = tr->line_len_mm;
        tr->v_ref_mm_s    = 0.0f;
        tr->acc_ref_mm_s2 = 0.0f;
        tr->trans_done    = true;
        tr->ref_x_mm      = s_motion.target_pose.x_mm;
        tr->ref_y_mm      = s_motion.target_pose.y_mm;
    }
    else
    {
        tr->s_mm     += step;
        tr->ref_x_mm  = tr->start_x_mm + tr->dir_x * tr->s_mm;
        tr->ref_y_mm  = tr->start_y_mm + tr->dir_y * tr->s_mm;
    }
}

/* 推进航向参考剖面一步：沿最短方向，角加速度/角速度限幅，同样按 sqrt(2*alpha*rem) 制动 */
static void motion_traj_step_yaw(MotionTraj_t *tr, float dt_s)
{
    float rem;
    float abs_rem;
    float sign;
    float brake;
    float w_bound;
    float w_step;
    float w_old;
    float yaw_inc;

    if (tr->yaw_done)
    {
        tr->wz_ref_deg_s    = 0.0f;
        tr->alpha_ref_deg_s2 = 0.0f;
        return;
    }

    rem     = motion_wrap_deg(s_motion.target_pose.yaw_deg - tr->yaw_ref_deg);
    abs_rem = fabsf(rem);
    if (abs_rem <= 1e-3f)
    {
        tr->yaw_ref_deg     = s_motion.target_pose.yaw_deg;
        tr->wz_ref_deg_s    = 0.0f;
        tr->alpha_ref_deg_s2 = 0.0f;
        tr->yaw_done        = true;
        return;
    }

    sign    = (rem >= 0.0f) ? 1.0f : -1.0f;
    brake   = sqrtf(2.0f * MOTION_TRAJ_MAX_ANG_ACCEL_DEG_S2 * abs_rem);
    w_bound = sign * ((brake < MOTION_TRAJ_MAX_ANGULAR_DEG_S) ? brake : MOTION_TRAJ_MAX_ANGULAR_DEG_S);
    w_step  = MOTION_TRAJ_MAX_ANG_ACCEL_DEG_S2 * dt_s;
    w_old   = tr->wz_ref_deg_s;
    tr->wz_ref_deg_s += motion_clamp(w_bound - tr->wz_ref_deg_s, -w_step, w_step);
    tr->alpha_ref_deg_s2 = (tr->wz_ref_deg_s - w_old) / dt_s;

    yaw_inc = tr->wz_ref_deg_s * dt_s;
    if (fabsf(yaw_inc) >= (abs_rem - 1e-4f))
    {
        /* 到达参考航向：吸附到目标并结束航向剖面（结束时不再施加惯性补偿） */
        tr->yaw_ref_deg      = s_motion.target_pose.yaw_deg;
        tr->wz_ref_deg_s     = 0.0f;
        tr->alpha_ref_deg_s2 = 0.0f;
        tr->yaw_done         = true;
    }
    else
    {
        tr->yaw_ref_deg = motion_wrap_deg(tr->yaw_ref_deg + yaw_inc);
    }
}

/* MOVE_TO_POSE 一个控制周期：更新参考轨迹 -> 前馈 + 反馈 -> 输出车体速度 */
static error_code_t motion_move_to_pose_step(const MecanumPose_t *pose, float dt_s,
                                             MecanumVelocity_t *out)
{
    MotionTraj_t *tr          = &s_motion.traj;
    float         ex_target   = s_motion.target_pose.x_mm - pose->x_mm;
    float         ey_target   = s_motion.target_pose.y_mm - pose->y_mm;
    float         eyaw_target = motion_wrap_deg(s_motion.target_pose.yaw_deg - pose->yaw_deg);
    float         ex_ref;
    float         ey_ref;
    float         eyaw_ref;
    float         corr_x;
    float         corr_y;
    float         corr_mag;
    float         v_ff;
    float         wz_ff;
    float         vx_world;
    float         vy_world;
    float         vx_body;
    float         vy_body;
    float         wz_corr;
    float         wz_deg_s;

    /* 1) 到位判定：参考轨迹已规划完，且里程计实际位姿进入到位容差 */
    if (tr->trans_done && tr->yaw_done &&
        (fabsf(ex_target) <= MOTION_POS_TOLERANCE_MM) &&
        (fabsf(ey_target) <= MOTION_POS_TOLERANCE_MM) &&
        (fabsf(eyaw_target) <= MOTION_YAW_TOLERANCE_DEG))
    {
        s_motion.mode     = MOTION_MODE_IDLE;
        out->vx_mm_s      = 0.0f;
        out->vy_mm_s      = 0.0f;
        out->wz_rad_s     = 0.0f;
        return ERR_NONE;
    }

    /* 2) 推进参考轨迹（前馈）：平移与航向各自受限梯形剖面 */
    motion_traj_step_translation(tr, dt_s);
    motion_traj_step_yaw(tr, dt_s);

    /* 3) 反馈：误差 = 参考位姿（梯形轨迹当前期望值） − 实际位姿（里程计） */
    ex_ref   = tr->ref_x_mm - pose->x_mm;
    ey_ref   = tr->ref_y_mm - pose->y_mm;
    eyaw_ref = motion_wrap_deg(tr->yaw_ref_deg - pose->yaw_deg);

    corr_x   = MOTION_TRAJ_POS_FB_KP * ex_ref;
    corr_y   = MOTION_TRAJ_POS_FB_KP * ey_ref;
    corr_mag = sqrtf(corr_x * corr_x + corr_y * corr_y);
    if (corr_mag > MOTION_TRAJ_POS_CORR_MAX_MM_S)
    {
        float scale = MOTION_TRAJ_POS_CORR_MAX_MM_S / corr_mag;

        corr_x *= scale;
        corr_y *= scale;
    }
    wz_corr = motion_clamp(MOTION_TRAJ_YAW_FB_KP * eyaw_ref,
                           -MOTION_TRAJ_YAW_CORR_MAX_DEG_S, MOTION_TRAJ_YAW_CORR_MAX_DEG_S);

    /* 4) 前馈（参考速度 + 速度环滞后补偿 tau*dv/dt）+ 反馈，合成世界系速度后下发给车体系 */
    v_ff = tr->v_ref_mm_s + MOTION_TRAJ_LAG_COMP_S * tr->acc_ref_mm_s2;
    if (v_ff < 0.0f)
    {
        v_ff = 0.0f; /* 不前馈倒车；末段制动由反馈项处理 */
    }
    wz_ff    = tr->wz_ref_deg_s + MOTION_TRAJ_LAG_COMP_S * tr->alpha_ref_deg_s2;
    vx_world = tr->dir_x * v_ff + corr_x;
    vy_world = tr->dir_y * v_ff + corr_y;
    wz_deg_s = motion_clamp(wz_ff + wz_corr,
                            -MOTION_MAX_ANGULAR_DEG_S, MOTION_MAX_ANGULAR_DEG_S);

    motion_world_to_body(vx_world, vy_world, pose->yaw_deg, &vx_body, &vy_body);
    out->vx_mm_s  = vx_body;
    out->vy_mm_s  = vy_body;
    out->wz_rad_s = wz_deg_s * MOTION_DEG2RAD;
    return ERR_NONE;
}

/* ------------------------------------------------------------------------- */

error_code_t Motion_Init(void)
{
    error_code_t err;

    err = Pid_Init(&s_motion.pid_x, MOTION_PID_X_KP, MOTION_PID_X_KI, MOTION_PID_X_KD,
                   -MOTION_MAX_LINEAR_MM_S, MOTION_MAX_LINEAR_MM_S);
    if (err != ERR_NONE)
    {
        return err;
    }
    err = Pid_Init(&s_motion.pid_y, MOTION_PID_Y_KP, MOTION_PID_Y_KI, MOTION_PID_Y_KD,
                   -MOTION_MAX_LINEAR_MM_S, MOTION_MAX_LINEAR_MM_S);
    if (err != ERR_NONE)
    {
        return err;
    }
    err = Pid_Init(&s_motion.pid_yaw, MOTION_PID_YAW_KP, MOTION_PID_YAW_KI, MOTION_PID_YAW_KD,
                   -MOTION_MAX_ANGULAR_DEG_S, MOTION_MAX_ANGULAR_DEG_S);
    if (err != ERR_NONE)
    {
        return err;
    }

    s_motion.mode           = MOTION_MODE_IDLE;
    s_motion.target_pose    = (MecanumPose_t){0.0f, 0.0f, 0.0f};
    s_motion.target_vx      = 0.0f;
    s_motion.target_vy      = 0.0f;
    s_motion.target_yaw     = 0.0f;
    s_motion.world_velocity = (MecanumVelocity_t){0.0f, 0.0f, 0.0f};
    memset(&s_motion.traj, 0, sizeof(s_motion.traj));
    s_motion.initialized    = true;
    return ERR_NONE;
}

error_code_t Motion_MoveToPose(const MecanumPose_t *target_pose)
{
    error_code_t  err;
    MecanumPose_t current;

    if (target_pose == NULL)
    {
        return ERR_PARAM;
    }
    if (!s_motion.initialized)
    {
        return ERR_STATE;
    }
    err = ChassisOdometry_GetPose(&current);
    if (err != ERR_NONE)
    {
        return err;
    }

    s_motion.target_pose.x_mm    = target_pose->x_mm;
    s_motion.target_pose.y_mm    = target_pose->y_mm;
    s_motion.target_pose.yaw_deg = motion_wrap_deg(target_pose->yaw_deg);
    Pid_Reset(&s_motion.pid_x);
    Pid_Reset(&s_motion.pid_y);
    Pid_Reset(&s_motion.pid_yaw);
    motion_traj_plan(&current);
    s_motion.mode = MOTION_MODE_MOVE_TO_POSE;
    return ERR_NONE;
}

error_code_t Motion_SetHeadingSpeed(float vx_mm_s, float vy_mm_s, float heading_deg)
{
    float speed;

    if ((vx_mm_s != vx_mm_s) || (vy_mm_s != vy_mm_s) || (heading_deg != heading_deg)) /* NaN */
    {
        return ERR_PARAM;
    }
    if (!s_motion.initialized)
    {
        return ERR_STATE;
    }

    /* 车体平移速度矢量按最大模长限幅，方向保持不变（斜向不超速） */
    speed = sqrtf(vx_mm_s * vx_mm_s + vy_mm_s * vy_mm_s);
    if (speed > MOTION_MAX_LINEAR_MM_S)
    {
        float scale = MOTION_MAX_LINEAR_MM_S / speed;

        vx_mm_s *= scale;
        vy_mm_s *= scale;
    }

    s_motion.target_vx  = vx_mm_s;
    s_motion.target_vy  = vy_mm_s;
    s_motion.target_yaw = motion_wrap_deg(heading_deg);
    Pid_Reset(&s_motion.pid_yaw);
    s_motion.mode = MOTION_MODE_HEADING_SPEED;
    return ERR_NONE;
}

error_code_t Motion_SetWorldVelocity(const MecanumVelocity_t *world_velocity)
{
    if (world_velocity == NULL)
    {
        return ERR_PARAM;
    }
    if (!s_motion.initialized)
    {
        return ERR_STATE;
    }

    s_motion.world_velocity = *world_velocity;
    s_motion.mode           = MOTION_MODE_WORLD_VELOCITY;
    return ERR_NONE;
}

void Motion_Stop(void)
{
    s_motion.mode = MOTION_MODE_IDLE;
    if (s_motion.initialized)
    {
        Pid_Reset(&s_motion.pid_x);
        Pid_Reset(&s_motion.pid_y);
        Pid_Reset(&s_motion.pid_yaw);
        memset(&s_motion.traj, 0, sizeof(s_motion.traj));
        (void)motion_send(0.0f, 0.0f, 0.0f);
    }
}

bool Motion_IsDone(void)
{
    return s_motion.mode == MOTION_MODE_IDLE;
}

static void motion_output_set(MecanumVelocity_t *out, float vx_body, float vy_body, float wz_rad_s)
{
    out->vx_mm_s  = vx_body;
    out->vy_mm_s  = vy_body;
    out->wz_rad_s = wz_rad_s;
}

/* 计算本周期车体系速度输出（不写电机）；IDLE 时输出零速度。 */
static error_code_t motion_compute_output(float dt_s, MecanumVelocity_t *out)
{
    error_code_t  err;
    MecanumPose_t pose;

    if (!(dt_s > 0.0f) || (out == NULL))
    {
        return ERR_PARAM;
    }
    if (!s_motion.initialized)
    {
        return ERR_STATE;
    }

    /* 模式 3 也需要当前航向；其他模式需要位姿，统一先取当前世界系位姿 */
    err = ChassisOdometry_GetPose(&pose);
    if (err != ERR_NONE)
    {
        return err;
    }

    switch (s_motion.mode)
    {
    case MOTION_MODE_IDLE:
        motion_output_set(out, 0.0f, 0.0f, 0.0f);
        return ERR_NONE;

    case MOTION_MODE_MOVE_TO_POSE:
        return motion_move_to_pose_step(&pose, dt_s, out);

    case MOTION_MODE_HEADING_SPEED:
    {
        float eyaw     = motion_wrap_deg(s_motion.target_yaw - pose.yaw_deg);
        float wz_deg_s = Pid_Update(&s_motion.pid_yaw, eyaw, dt_s);

        /* 车体 vx/vy 平移（可前进/后退/横移/斜向），yaw 闭环转到并保持目标角度 */
        motion_output_set(out, s_motion.target_vx, s_motion.target_vy,
                          wz_deg_s * MOTION_DEG2RAD);
        return ERR_NONE;
    }

    case MOTION_MODE_WORLD_VELOCITY:
    {
        float vx_body;
        float vy_body;
        float wz = motion_clamp(s_motion.world_velocity.wz_rad_s,
                                -MOTION_MAX_ANGULAR_DEG_S * MOTION_DEG2RAD,
                                MOTION_MAX_ANGULAR_DEG_S * MOTION_DEG2RAD);

        motion_world_to_body(s_motion.world_velocity.vx_mm_s,
                             s_motion.world_velocity.vy_mm_s,
                             pose.yaw_deg, &vx_body, &vy_body);
        motion_output_set(out, vx_body, vy_body, wz);
        return ERR_NONE;
    }

    default:
        return ERR_STATE;
    }
}

error_code_t Motion_UpdateVelocity(float dt_s, MecanumVelocity_t *out_velocity)
{
    if (out_velocity == NULL)
    {
        return ERR_PARAM;
    }
    return motion_compute_output(dt_s, out_velocity);
}

error_code_t Motion_Update(float dt_s)
{
    MecanumVelocity_t body;
    bool              was_idle = s_motion.initialized &&
                                 (s_motion.mode == MOTION_MODE_IDLE);
    error_code_t      err;

    err = motion_compute_output(dt_s, &body);
    if (err != ERR_NONE)
    {
        return err;
    }
    if (was_idle)
    {
        return ERR_NONE; /* 保持旧行为：IDLE 时不下发 */
    }
    return ChassisControl_SetBodyVelocity(&body);
}
