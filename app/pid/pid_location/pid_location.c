/**
 * @file pid_location.c
 * @brief 位置式 PID 控制器实现
 */
#include "pid_location.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bsp_dwt.h"

/* 对称限幅并兜底非有限值 */
static float clamp_f(float val, float limit) {
  if (!isfinite(val) || !isfinite(limit) || (limit <= 0.0f)) {
    return 0.0f;
  }
  if (val > limit) {
    return limit;
  }
  if (val < -limit) {
    return -limit;
  }
  return val;
}

/* 1. 计算积分项（含梯形积分、变速积分、条件积分抗饱和与积分限幅） */
static void calc_integral(pid_loc_t *pid, float dt, bool continuity) {
  if (pid->cfg.ki == 0.0f) {
    pid->i_term = 0.0f;
    pid->i_out = 0.0f;
    return;
  }

  /* 梯形积分 vs 矩形积分 */
  if ((pid->cfg.improve & PID_LOC_IMPROVE_TRAPEZOID_INTEGRAL) && continuity) {
    pid->i_term = pid->cfg.ki * 0.5f * (pid->err + pid->last_err) * dt;
  } else {
    pid->i_term = pid->cfg.ki * pid->err * dt;
  }

  /* 变速积分（误差与累计积分同向增长时按 [coef_b, coef_a + coef_b] 线性衰减） */
  if ((pid->cfg.improve & PID_LOC_IMPROVE_CHANGING_INTEGRATION_RATE) &&
      ((pid->err * pid->i_out) > 0.0f) && (pid->cfg.coef_a > 0.0f)) {
    const float abs_err = fabsf(pid->err);
    if (abs_err > (pid->cfg.coef_a + pid->cfg.coef_b)) {
      pid->i_term = 0.0f;
    } else if (abs_err > pid->cfg.coef_b) {
      pid->i_term *=
          (pid->cfg.coef_a + pid->cfg.coef_b - abs_err) / pid->cfg.coef_a;
    }
  }

  /* 积分限幅与标准条件积分抗饱和 */
  if (!(pid->cfg.improve & PID_LOC_IMPROVE_INTEGRAL_LIMIT)) {
    pid->i_out += pid->i_term;
    return;
  }

  const float temp_out = pid->p_out + pid->i_out + pid->i_term + pid->d_out;
  if ((fabsf(temp_out) > pid->cfg.max_out) &&
      ((pid->i_term * temp_out) > 0.0f)) {
    pid->i_term = 0.0f;
  }
  pid->i_out = clamp_f(pid->i_out + pid->i_term, pid->cfg.integral_limit);
}

/* 2. 计算微分项（含微分先行、微分一阶低通滤波，首帧/超时跳过防冲击） */
static void calc_derivative(pid_loc_t *pid, float dt, bool continuity) {
  if (!continuity || (pid->cfg.kd == 0.0f)) {
    pid->d_out = 0.0f;
    return;
  }

  if (pid->cfg.improve & PID_LOC_IMPROVE_DERIVATIVE_ON_MEASUREMENT) {
    pid->d_out = pid->cfg.kd * (pid->last_measure - pid->measure) / dt;
  } else {
    pid->d_out = pid->cfg.kd * (pid->err - pid->last_err) / dt;
  }

  if (!(pid->cfg.improve & PID_LOC_IMPROVE_DERIVATIVE_FILTER) ||
      (pid->cfg.derivative_lpf_rc <= 0.0f)) {
    return;
  }

  const float alpha = dt / (pid->cfg.derivative_lpf_rc + dt);
  pid->d_out = alpha * pid->d_out + (1.0f - alpha) * pid->last_d_out;
}

err_t pid_loc_init(pid_loc_t *pid, const pid_loc_cfg_t *cfg) {
  if ((pid == NULL) || (cfg == NULL)) {
    return PTR_NULL;
  }

  if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
      !isfinite(cfg->max_out) || !isfinite(cfg->deadband) ||
      !isfinite(cfg->integral_limit) || !isfinite(cfg->coef_a) ||
      !isfinite(cfg->coef_b) || !isfinite(cfg->output_lpf_rc) ||
      !isfinite(cfg->derivative_lpf_rc)) {
    return ARG_ERR;
  }

  if ((cfg->max_out <= 0.0f) || (cfg->deadband < 0.0f) ||
      (cfg->integral_limit < 0.0f) || (cfg->output_lpf_rc < 0.0f) ||
      (cfg->derivative_lpf_rc < 0.0f)) {
    return ARG_ERR;
  }

  if (((cfg->improve & PID_LOC_IMPROVE_INTEGRAL_LIMIT) != 0U) &&
      (cfg->integral_limit <= 0.0f)) {
    return ARG_ERR;
  }

  if (((cfg->improve & PID_LOC_IMPROVE_CHANGING_INTEGRATION_RATE) != 0U) &&
      ((cfg->coef_a <= 0.0f) || (cfg->coef_b < 0.0f))) {
    return ARG_ERR;
  }

  memset(pid, 0, sizeof(*pid));
  pid->cfg = *cfg;
  pid->initialized = true;
  (void)DWT_GetDeltaT(&pid->dwt_cnt);
  return OK;
}

void pid_loc_reset(pid_loc_t *pid) {
  if (pid == NULL) {
    return;
  }

  pid->target = 0.0f;
  pid->measure = 0.0f;
  pid->last_measure = 0.0f;
  pid->err = 0.0f;
  pid->last_err = 0.0f;

  pid->p_out = 0.0f;
  pid->i_out = 0.0f;
  pid->i_term = 0.0f;
  pid->d_out = 0.0f;
  pid->last_d_out = 0.0f;

  pid->out = 0.0f;
  pid->last_out = 0.0f;
  pid->dt = 0.0f;
  pid->has_last = false;
  (void)DWT_GetDeltaT(&pid->dwt_cnt);
}

float pid_loc_calc(pid_loc_t *pid, float target, float measure) {
  if ((pid == NULL) || !pid->initialized) {
    return 0.0f;
  }
  if (!isfinite(target) || !isfinite(measure)) {
    pid->out = 0.0f;
    return 0.0f;
  }

  float dt = DWT_GetDeltaT(&pid->dwt_cnt);
  if (!isfinite(dt) || (dt <= PID_DT_MIN_S)) {
    return pid->out;
  }

  bool dt_timeout = false;
  if (dt > PID_DT_MAX_S) {
    dt = PID_DT_MAX_S;
    dt_timeout = true;
  }
  const bool continuity = pid->has_last && !dt_timeout;

  pid->dt = dt;
  pid->target = target;
  pid->measure = measure;
  pid->err = target - measure;

  /* 仅当配置了正死区且误差落入死区内时跳过 PID；deadband == 0 时关闭死区 */
  if ((pid->cfg.deadband > 0.0f) && (fabsf(pid->err) <= pid->cfg.deadband)) {
    pid->p_out = 0.0f;
    pid->i_term = 0.0f;
    pid->d_out = 0.0f;
    pid->out = 0.0f;
  } else {
    pid->p_out = pid->cfg.kp * pid->err;
    calc_derivative(pid, dt, continuity);
    calc_integral(pid, dt, continuity);

    pid->out = pid->p_out + pid->i_out + pid->d_out;

    if ((pid->cfg.improve & PID_LOC_IMPROVE_OUTPUT_FILTER) &&
        (pid->cfg.output_lpf_rc > 0.0f) && continuity) {
      const float alpha = dt / (pid->cfg.output_lpf_rc + dt);
      pid->out = alpha * pid->out + (1.0f - alpha) * pid->last_out;
    }
    pid->out = clamp_f(pid->out, pid->cfg.max_out);
  }

  pid->last_measure = pid->measure;
  pid->last_err = pid->err;
  pid->last_d_out = pid->d_out;
  pid->last_out = pid->out;
  pid->has_last = true;
  return pid->out;
}
