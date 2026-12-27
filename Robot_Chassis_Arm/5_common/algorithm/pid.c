/*!
 * @file    pid.c
 * @brief   通用 PID 控制器实现：位置式 + 输出限幅 + 饱和冻结积分，增量式 + 抗饱和。
 */

#include "pid.h"

#define PID_SECOND_DIFF_COEFF (2.0f) /*!< 二阶差分 e[k] - 2·e[k-1] + e[k-2] 的系数 */

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验限幅区间后保存增益与限幅，并复位历史状态。
 */
error_code_m Pid_Init(PidController_t *pid, float kp, float ki, float kd, float out_min,
                      float out_max) {
	/* 1：检查输入指针 */
	if (pid == NULL) {
		return ERR_PARAM;
	}

	/* 2：限幅区间必须有效，下限小于上限 */
	if (!(out_min < out_max)) {
		return ERR_PARAM;
	}

	/* 3：保存增益与限幅，清零积分/微分历史 */
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
	pid->out_min = out_min;
	pid->out_max = out_max;
	Pid_Reset(pid);
	return ERR_NONE;
}

/*!
 * @brief 清零积分、误差历史与输出，增益和限幅保持不变。
 */
void Pid_Reset(PidController_t *pid) {
	/* 1：检查输入指针 */
	if (pid == NULL) {
		return;
	}

	/* 2：复位位置式与增量式共用的历史状态 */
	pid->integral = 0.0f;
	pid->prev_error = 0.0f;
	pid->prev2_error = 0.0f;
	pid->output = 0.0f;
	pid->has_prev = false;
}

/*!
 * @brief 位置式 PID：P + I + D 求和后限幅，饱和时冻结积分。
 */
float Pid_Update_Position(PidController_t *pid, float error, float dt_s) {
	float p;
	float d = 0.0f;
	float integral_new;
	float out;

	/* 1：检查输入指针与采样周期 */
	if ((pid == NULL) || !(dt_s > 0.0f)) {
		return 0.0f;
	}

	/* 2：比例项 */
	p = pid->kp * error;

	/* 3：微分项：首拍没有历史误差，保持 0 避免冲击 */
	if (pid->has_prev) {
		d = pid->kd * (error - pid->prev_error) / dt_s;
	}

	/* 4：积分累加并计算未限幅输出 */
	integral_new = pid->integral + error * dt_s;
	out = p + pid->ki * integral_new + d;

	/* 5：输出限幅；饱和时放弃本拍积分增量，防止积分饱和 */
	if (out > pid->out_max) {
		out = pid->out_max;
		integral_new = pid->integral;
	} else if (out < pid->out_min) {
		out = pid->out_min;
		integral_new = pid->integral;
	}

	/* 6：保存本拍积分与误差 */
	pid->integral = integral_new;
	pid->prev_error = error;
	pid->has_prev = true;
	return out;
}

/*!
 * @brief 增量式 PID：计算本拍增量 Δu，累加后限幅，边界处同向误差不累加积分。
 */
float Pid_Update_Incremental(PidController_t *pid, float error, float dt_s) {
	float delta;
	float next;
	bool saturated_same_dir;

	/* 1：检查输入指针与采样周期 */
	if ((pid == NULL) || !(dt_s > 0.0f)) {
		return 0.0f;
	}

	/* 2：首拍没有历史误差，按 Kp*e + Ki*e*dt 启动，微分项为 0 */
	if (!pid->has_prev) {
		pid->prev_error = error;
		pid->prev2_error = error;
		pid->has_prev = true;
		delta = pid->kp * error + pid->ki * error * dt_s;
	} else {
		/* 3：非首拍：一阶差分 Δe 与二阶差分 Δ²e */
		float d_error = error - pid->prev_error;
		float dd_error = error - PID_SECOND_DIFF_COEFF * pid->prev_error + pid->prev2_error;

		/* 4：比例与微分项构成的增量 */
		delta = pid->kp * d_error + pid->kd * dd_error / dt_s;

		/* 5：输出已顶在限幅边界且误差仍往同方向推时，本次不累加积分项 */
		saturated_same_dir = ((pid->output >= pid->out_max) && (error > 0.0f)) ||
		                     ((pid->output <= pid->out_min) && (error < 0.0f));
		if (!saturated_same_dir) {
			delta += pid->ki * error * dt_s;
		}

		/* 6：误差历史后移一拍 */
		pid->prev2_error = pid->prev_error;
		pid->prev_error = error;
	}

	/* 7：累加输出并限幅 */
	next = pid->output + delta;
	if (next > pid->out_max) {
		next = pid->out_max;
	} else if (next < pid->out_min) {
		next = pid->out_min;
	}
	pid->output = next;
	return pid->output;
}
