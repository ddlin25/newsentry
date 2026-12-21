/**
 * @file pid_incremental.c
 * @brief 增量式 PID 控制器实现
 */
#include "pid_incremental.h"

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

/* 1. 计算本轮积分增量 ΔI */
static void calc_integral_inc(pid_inc_t *pid, float dt, bool dt_timeout) {
  if (pid->cfg.ki == 0.0f) {
    pid->i_inc = 0.0f;
    return;
  }

  /* 梯形积分 vs 普通矩形积分 */
  if ((pid->cfg.improve & PID_INC_IMPROVE_TRAPEZOID_INTEGRAL) &&
      (pid->sample_cnt >= 1U) && !dt_timeout) {
    pid->i_inc = pid->cfg.ki * 0.5f * (pid->err + pid->last_err) * dt;
  } else {
    pid->i_inc = pid->cfg.ki * pid->err * dt;
  }

  /* 变速积分：误差 <= B 满额，(B, A+B] 线性衰减，> A+B 清零 */
  if ((pid->cfg.improve & PID_INC_IMPROVE_CHANGING_INTEGRATION_RATE) &&
      (pid->cfg.coef_a > 0.0f)) {
    const float abs_err = fabsf(pid->err);
    if (abs_err > (pid->cfg.coef_a + pid->cfg.coef_b)) {
      pid->i_inc = 0.0f;
    } else if (abs_err > pid->cfg.coef_b) {
      pid->i_inc *=
          (pid->cfg.coef_a + pid->cfg.coef_b - abs_err) / pid->cfg.coef_a;
    }
  }

  /* 饱和方向冻结 + 单步积分增量限幅 */
  if (pid->cfg.improve & PID_INC_IMPROVE_INTEGRAL_LIMIT) {
    if ((fabsf(pid->last_raw_out) >= pid->cfg.max_out) &&
        ((pid->i_inc * pid->last_raw_out) > 0.0f)) {
      pid->i_inc = 0.0f;
    }
    pid->i_inc = clamp_f(pid->i_inc, pid->cfg.integral_limit);
  }
}

/* 2. 计算本轮微分增量 ΔD */
static void calc_derivative_inc(pid_inc_t *pid, float dt, bool dt_timeout) {
  /* 前两帧历史未攒够或发生超长停顿，不做微分以防冲击 */
  if ((pid->sample_cnt < 2U) || dt_timeout || (pid->cfg.kd == 0.0f)) {
    pid->d_inc = 0.0f;
    pid->last_d_inc = 0.0f;
    return;
  }

  if (pid->cfg.improve & PID_INC_IMPROVE_DERIVATIVE_ON_MEASUREMENT) {
    /* 微分先行：测量值二阶差分，防目标阶跃冲击 */
    pid->d_inc =
        -pid->cfg.kd *
        (pid->measure - 2.0f * pid->last_measure + pid->last2_measure) / dt;
  } else {
    /* 标准增量式微分：ΔD = Kd * (e(k) - 2*e(k-1) + e(k-2)) / dt */
    pid->d_inc =
        pid->cfg.kd * (pid->err - 2.0f * pid->last_err + pid->last2_err) / dt;
  }

  if ((pid->cfg.improve & PID_INC_IMPROVE_DERIVATIVE_FILTER) &&
      (pid->cfg.derivative_lpf_rc > 0.0f)) {
    const float alpha = dt / (pid->cfg.derivative_lpf_rc + dt);
    pid->d_inc = alpha * pid->d_inc + (1.0f - alpha) * pid->last_d_inc;
  }
  pid->last_d_inc = pid->d_inc;
}

/* 3. 计算本轮目标比例前馈增量 ΔFF = Kf * (target - last_target) */
static float calc_feedforward_inc(const pid_inc_t *pid) {
  if (!(pid->cfg.improve & PID_INC_IMPROVE_FEEDFORWARD) ||
      (pid->cfg.kf == 0.0f)) {
    return 0.0f;
  }

  float ff_inc = pid->cfg.kf * (pid->target - pid->last_target);
  if (pid->cfg.feedforward_max > 0.0f) {
    ff_inc = clamp_f(ff_inc, pid->cfg.feedforward_max);
  }
  return ff_inc;
}

err_t pid_inc_init(pid_inc_t *pid, const pid_inc_cfg_t *cfg) {
  if ((pid == NULL) || (cfg == NULL)) {
    return PTR_NULL;
  }

  if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
      !isfinite(cfg->max_out) || !isfinite(cfg->deadband) ||
      !isfinite(cfg->integral_limit) || !isfinite(cfg->coef_a) ||
      !isfinite(cfg->coef_b) || !isfinite(cfg->output_lpf_rc) ||
      !isfinite(cfg->derivative_lpf_rc) || !isfinite(cfg->kf) ||
      !isfinite(cfg->feedforward_max)) {
    return ARG_ERR;
  }

  if ((cfg->max_out <= 0.0f) || (cfg->deadband < 0.0f) ||
      (cfg->integral_limit < 0.0f) || (cfg->output_lpf_rc < 0.0f) ||
      (cfg->derivative_lpf_rc < 0.0f) || (cfg->feedforward_max < 0.0f)) {
    return ARG_ERR;
  }

  if (((cfg->improve & PID_INC_IMPROVE_INTEGRAL_LIMIT) != 0U) &&
      (cfg->integral_limit <= 0.0f)) {
    return ARG_ERR;
  }

  if (((cfg->improve & PID_INC_IMPROVE_CHANGING_INTEGRATION_RATE) != 0U) &&
      ((cfg->coef_a <= 0.0f) || (cfg->coef_b < 0.0f))) {
    return ARG_ERR;
  }

  memset(pid, 0, sizeof(*pid));
  pid->cfg = *cfg;
  pid->initialized = true;
  (void)DWT_GetDeltaT(&pid->dwt_cnt);
  return OK;
}

void pid_inc_reset(pid_inc_t *pid) {
  if (pid == NULL) {
    return;
  }

  pid->target = 0.0f;
  pid->last_target = 0.0f;
  pid->measure = 0.0f;
  pid->last_measure = 0.0f;
  pid->last2_measure = 0.0f;

  pid->err = 0.0f;
  pid->last_err = 0.0f;
  pid->last2_err = 0.0f;

  pid->p_inc = 0.0f;
  pid->i_inc = 0.0f;
  pid->d_inc = 0.0f;
  pid->last_d_inc = 0.0f;
  pid->out_inc = 0.0f;

  pid->last_raw_out = 0.0f;
  pid->out = 0.0f;
  pid->last_out = 0.0f;
  pid->dt = 0.0f;
  pid->sample_cnt = 0U;
  (void)DWT_GetDeltaT(&pid->dwt_cnt);
}

float pid_inc_calc(pid_inc_t *pid, float target, float measure) {
  if ((pid == NULL) || !pid->initialized) {
    return 0.0f;
  }
  if (!isfinite(target) || !isfinite(measure)) {
    pid->out_inc = 0.0f;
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

  /* 1. 滚动保存历史状态 */
  pid->dt = dt;
  pid->last2_measure = pid->last_measure;
  pid->last_measure = pid->measure;
  pid->last_target = pid->target;
  pid->last2_err = pid->last_err;
  pid->last_err = pid->err;

  /* 2. 更新本轮目标、反馈与误差 */
  pid->target = target;
  pid->measure = measure;
  pid->err = target - measure;

  /* 3. 正死区内保持上次输出不变；deadband == 0 时关闭死区 */
  if ((pid->cfg.deadband > 0.0f) && (fabsf(pid->err) <= pid->cfg.deadband)) {
    pid->p_inc = 0.0f;
    pid->i_inc = 0.0f;
    pid->d_inc = 0.0f;
    pid->last_d_inc = 0.0f;
    pid->out_inc = 0.0f;
    pid->last_raw_out = pid->out;
    if (pid->sample_cnt < 2U) {
      pid->sample_cnt++;
    }
    return pid->out;
  }

  /* 4. 计算 ΔP、ΔI、ΔD、ΔFF */
  pid->p_inc = pid->cfg.kp * (pid->err - pid->last_err);
  calc_integral_inc(pid, dt, dt_timeout);
  calc_derivative_inc(pid, dt, dt_timeout);
  const float ff_inc = calc_feedforward_inc(pid);

  /* 5. 在内部未滤波总输出上累加增量，避免输出低通滤波衰减环路增益 */
  pid->out_inc = pid->p_inc + pid->i_inc + pid->d_inc + ff_inc;
  const float raw_out =
      clamp_f(pid->last_raw_out + pid->out_inc, pid->cfg.max_out);
  pid->last_raw_out = raw_out;

  /* 6. 总输出一阶低通滤波（稳态增益为 1） */
  if ((pid->cfg.improve & PID_INC_IMPROVE_OUTPUT_FILTER) &&
      (pid->cfg.output_lpf_rc > 0.0f) && (pid->sample_cnt >= 1U) &&
      !dt_timeout) {
    const float alpha = dt / (pid->cfg.output_lpf_rc + dt);
    pid->out = alpha * raw_out + (1.0f - alpha) * pid->last_out;
  } else {
    pid->out = raw_out;
  }

  /* 7. 最终输出限幅 */
  pid->out = clamp_f(pid->out, pid->cfg.max_out);
  pid->last_out = pid->out;

  if (pid->sample_cnt < 2U) {
    pid->sample_cnt++;
  }
  return pid->out;
}
