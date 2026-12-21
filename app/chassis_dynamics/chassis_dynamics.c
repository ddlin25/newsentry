/**
 * @file chassis_dynamics.c
 * @brief 麦克纳姆轮底盘运动学逆解（含质心偏置/单轮微调）与姿态重力前馈实现
 */
#include "chassis_dynamics.h"

#include <math.h>
#include <stddef.h>

/* ==================== 物理常量 ==================== */
#define CHASSIS_GRAVITY_N (20.0f)           /* 车重等效项（用于 IMU 重力前馈） */
#define CHASSIS_WHEEL_RADIUS_M (0.076f)     /* 麦轮半径 (m) */
#define CHASSIS_TORQUE_TO_CURRENT (1000.0f) /* 力矩到电流换算系数 */
#define CHASSIS_SQRT2_OVER_2 (0.70710678118f)
#define CHASSIS_SQRT2 (1.41421356237f)

#define CHASSIS_COM_RATIO_MAX (0.8f) /* 等效偏移安全上限，防止单侧权重趋近 0 */
#define CHASSIS_TRIM_MIN (0.05f)
#define CHASSIS_TRIM_MAX (1.0f)

/* ==================== 内部状态 ==================== */
/* 分轴解耦权重：dy 调节左右直行权重，dx 调节前后横移权重，wz 保持对称 */
static float s_wx_left = 1.0f;
static float s_wx_right = 1.0f;
static float s_wy_front = 1.0f;
static float s_wy_rear = 1.0f;

static float s_k_trim[CHASSIS_DYNAMICS_WHEEL_COUNT] = {
    1.0f, 1.0f, 1.0f, 1.0f,
};

static float s_pitch = 0.0f;
static float s_roll = 0.0f;
static float s_mp = 0.0f;

static float clamp_range(float val, float min_val, float max_val) {
  if (!isfinite(val)) {
    return min_val;
  }
  if (val < min_val) {
    return min_val;
  }
  if (val > max_val) {
    return max_val;
  }
  return val;
}

void chassis_dynamics_set_config(const chassis_dynamics_config_t *cfg) {
  if (cfg == NULL) {
    return;
  }
  if (!isfinite(cfg->half_wheelbase_m) || !isfinite(cfg->half_track_m) ||
      !isfinite(cfg->dx_m) || !isfinite(cfg->dy_m) ||
      !isfinite(cfg->com_gain)) {
    return;
  }
  if ((cfg->half_wheelbase_m <= 0.0f) || (cfg->half_track_m <= 0.0f)) {
    return;
  }

  const float gain = clamp_range(cfg->com_gain, 0.0f, CHASSIS_COM_GAIN_MAX);
  const float dx =
      clamp_range(gain * (cfg->dx_m / cfg->half_wheelbase_m),
                  -CHASSIS_COM_RATIO_MAX, CHASSIS_COM_RATIO_MAX);
  const float dy = clamp_range(gain * (cfg->dy_m / cfg->half_track_m),
                               -CHASSIS_COM_RATIO_MAX, CHASSIS_COM_RATIO_MAX);

  const float inv_x = 1.0f / (1.0f + fabsf(dy));
  const float inv_y = 1.0f / (1.0f + fabsf(dx));

  s_wx_left = (1.0f + dy) * inv_x;
  s_wx_right = (1.0f - dy) * inv_x;
  s_wy_front = (1.0f + dx) * inv_y;
  s_wy_rear = (1.0f - dx) * inv_y;

  for (unsigned i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; ++i) {
    s_k_trim[i] =
        clamp_range(cfg->k_trim[i], CHASSIS_TRIM_MIN, CHASSIS_TRIM_MAX);
  }
}

void chassis_dynamics_set_attitude(float yaw, float pitch, float roll,
                                   float motor_yaw, float motor_pitch) {
  (void)yaw;
  (void)motor_yaw;
  if (!isfinite(pitch) || !isfinite(roll) || !isfinite(motor_pitch)) {
    return;
  }
  s_pitch = pitch;
  s_roll = roll;
  s_mp = motor_pitch;
}

void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float out[CHASSIS_DYNAMICS_WHEEL_COUNT]) {
  if (out == NULL) {
    return;
  }
  if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) {
    for (unsigned i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; ++i) {
      out[i] = 0.0f;
    }
    return;
  }

  const float s = CHASSIS_SQRT2_OVER_2;

  /* 原 sentry 实车验证通过的符号矩阵，输出顺序 [FL, FR, RL, RR] = [4, 3, 2, 1] */
  out[0] = (-s * vx * s_wx_left  - s * vy * s_wy_front + wz) * s_k_trim[0]; /* FL: 4号 */
  out[1] = ( s * vx * s_wx_right - s * vy * s_wy_front + wz) * s_k_trim[1]; /* FR: 3号 */
  out[2] = (-s * vx * s_wx_left  + s * vy * s_wy_rear  + wz) * s_k_trim[2]; /* RL: 2号 */
  out[3] = ( s * vx * s_wx_right + s * vy * s_wy_rear  + wz) * s_k_trim[3]; /* RR: 1号 */
}

void chassis_dynamics_feedforward(
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]) {
  if (out_current == NULL) {
    return;
  }

  const float p = s_pitch - s_mp;
  const float r = s_roll;
  const float q =
      CHASSIS_SQRT2 * CHASSIS_WHEEL_RADIUS_M * CHASSIS_TORQUE_TO_CURRENT;

  out_current[0] = (-CHASSIS_GRAVITY_N * sinf(r) - CHASSIS_GRAVITY_N * sinf(p)) * q;
  out_current[1] = ( CHASSIS_GRAVITY_N * sinf(r) - CHASSIS_GRAVITY_N * sinf(p)) * q;
  out_current[2] = (-CHASSIS_GRAVITY_N * sinf(r) + CHASSIS_GRAVITY_N * sinf(p)) * q;
  out_current[3] = ( CHASSIS_GRAVITY_N * sinf(r) + CHASSIS_GRAVITY_N * sinf(p)) * q;
}
