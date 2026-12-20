#include "imu_onboard.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bmi088_reg.h"
#include "bsp_dwt.h"
#include "comp_utils.h"
#include "task.h"

/* Mahony 6 轴滤波与加速度门限参数 */
#define IMU_MAHONY_TWO_KP           (1.0f)
#define IMU_MAHONY_TWO_KI           (0.002f)
#define IMU_MAHONY_INT_LIMIT        (0.1f)
#define IMU_ACCEL_GATE_MPS2         (2.5f)  /* |‖a‖ - g| 超限时暂停加速度修正，抗冲击/加速 */
#define IMU_CAL_GYRO_STILL_RAD_S    (0.30f) /* 开机初校静止门限（约 17 °/s） */
#define IMU_CAL_THERMAL_STILL_RAD_S (0.12f) /* 恒温精校静止门限（约 7 °/s） */
#define IMU_CAL_PEAK_TO_PEAK_RAD_S  (0.08f) /* 校准窗口峰峰值门限，拒绝轻微晃动 */

/* 恒温加热自包含 PI 参数（TIM10 ARR=999，严格限幅 80% 与 55℃ 过温断电保护） */
#define IMU_HEATER_KP               (160.0f)
#define IMU_HEATER_KI               (8.0f)
#define IMU_HEATER_INT_MAX          (500.0f)
#define IMU_HEATER_CCR_MAX          (800u)  /* 最高 80% 占空比，留热安全余量 */
#define IMU_HEATER_SAFE_MIN_C       (-20.0f)
#define IMU_HEATER_SAFE_MAX_C       (55.0f) /* 超过 55°C 强制归零断电防干烧 */
#define IMU_TEMP_READ_DIVIDER       (10u)   /* 每 10 ms 读一次温度并刷新加热占空比（100 Hz） */

static void imu_onboard_set_heater_ccr(IMUOnboard_t *self, uint16_t ccr) {
  if (!self->heater_enabled_ || (self->heater_htim_ == NULL)) {
    self->heater_ccr_ = 0u;
    return;
  }
  if (ccr > IMU_HEATER_CCR_MAX) {
    ccr = IMU_HEATER_CCR_MAX;
  }
  __HAL_TIM_SET_COMPARE(self->heater_htim_, self->heater_channel_, ccr);
  self->heater_ccr_ = ccr;
}

void imu_onboard_emergency_heater_off(void) {
  /* 直接操作寄存器强制 TIM10_CH1 占空比清零并关闭通道输出，中断/Fault 中安全可调用。 */
  TIM10->CCR1 = 0u;
  TIM10->CCER &= ~TIM_CCER_CC1E;
}

static void imu_onboard_update_heater(IMUOnboard_t *self, float temp_c,
                                      float dt_s) {
  if (!self->heater_enabled_ || (self->heater_htim_ == NULL)) {
    return;
  }

  /* 温度超限或传感器异常：立即关闭加热器并清零积分，严防干烧。 */
  if (!isfinite(temp_c) || (temp_c < IMU_HEATER_SAFE_MIN_C) ||
      (temp_c > IMU_HEATER_SAFE_MAX_C)) {
    self->heater_integral_ = 0.0f;
    self->temp_stable_ms_ = 0u;
    self->temp_settled_ = false;
    imu_onboard_set_heater_ccr(self, 0u);
    return;
  }

  const float err = self->heater_target_c_ - temp_c;
  self->heater_integral_ += err * IMU_HEATER_KI * dt_s;
  clampf(&self->heater_integral_, 0.0f, IMU_HEATER_INT_MAX);

  float out = (IMU_HEATER_KP * err) + self->heater_integral_;
  clampf(&out, 0.0f, (float)IMU_HEATER_CCR_MAX);
  imu_onboard_set_heater_ccr(self, (uint16_t)out);

  /* 判断是否已连续稳定在目标恒温带宽内（用于触发第二阶段恒温零偏精校）。 */
  if (fabsf(err) <= IMU_ONBOARD_TEMP_STABLE_BAND_C) {
    if (self->temp_stable_ms_ < IMU_ONBOARD_TEMP_STABLE_MS) {
      self->temp_stable_ms_ += IMU_TEMP_READ_DIVIDER;
    }
    if (self->temp_stable_ms_ >= IMU_ONBOARD_TEMP_STABLE_MS) {
      self->temp_settled_ = true;
    }
  } else {
    self->temp_stable_ms_ = 0u;
    self->temp_settled_ = false;
  }
}

static void imu_onboard_reset_cal_window(IMUOnboard_t *self) {
  self->cal_good_cnt_ = 0u;
  self->cal_sum_[0] = 0.0f;
  self->cal_sum_[1] = 0.0f;
  self->cal_sum_[2] = 0.0f;
  self->cal_min_[0] = 1.0e9f;
  self->cal_min_[1] = 1.0e9f;
  self->cal_min_[2] = 1.0e9f;
  self->cal_max_[0] = -1.0e9f;
  self->cal_max_[1] = -1.0e9f;
  self->cal_max_[2] = -1.0e9f;
}

static void imu_onboard_reset_calibration(IMUOnboard_t *self) {
  self->calibrated_ = false;
  self->thermal_calibrated_ = false;
  self->cal_total_cnt_ = 0u;
  imu_onboard_reset_cal_window(self);
}

static bool imu_onboard_accumulate_cal(IMUOnboard_t *self,
                                       const float raw_gyro[3],
                                       float still_limit) {
  const bool still = (fabsf(raw_gyro[0]) < still_limit) &&
                     (fabsf(raw_gyro[1]) < still_limit) &&
                     (fabsf(raw_gyro[2]) < still_limit);
  if (!still) {
    imu_onboard_reset_cal_window(self);
    return false;
  }

  for (uint8_t i = 0u; i < 3u; ++i) {
    if (raw_gyro[i] < self->cal_min_[i]) {
      self->cal_min_[i] = raw_gyro[i];
    }
    if (raw_gyro[i] > self->cal_max_[i]) {
      self->cal_max_[i] = raw_gyro[i];
    }
    if ((self->cal_max_[i] - self->cal_min_[i]) > IMU_CAL_PEAK_TO_PEAK_RAD_S) {
      imu_onboard_reset_cal_window(self);
      return false;
    }
    self->cal_sum_[i] += raw_gyro[i];
  }

  self->cal_good_cnt_++;
  return (self->cal_good_cnt_ >= IMU_ONBOARD_CAL_SAMPLES);
}

static void imu_onboard_align_from_accel(const float accel[3], float q[4]) {
  const float ax = accel[0];
  const float ay = accel[1];
  const float az = accel[2];
  const float norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
  if (!isfinite(norm) || (norm < 1.0f)) {
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
    return;
  }

  const float roll0 = atan2f(ay, az);
  const float pitch0 = atan2f(-ax, sqrtf((ay * ay) + (az * az)));

  const float cr = cosf(roll0 * 0.5f);
  const float sr = sinf(roll0 * 0.5f);
  const float cp = cosf(pitch0 * 0.5f);
  const float sp = sinf(pitch0 * 0.5f);

  /* yaw0 = 0 (cy = 1, sy = 0) 时的 ZYX 四元数。 */
  q[0] = cr * cp;
  q[1] = sr * cp;
  q[2] = cr * sp;
  q[3] = -sr * sp;
}

static void imu_onboard_mahony_step(IMUOnboard_t *self, const float gyro[3],
                                    const float accel[3], float dt_s,
                                    float q[4]) {
  float gx = gyro[0];
  float gy = gyro[1];
  float gz = gyro[2];

  const float a_norm = sqrtf((accel[0] * accel[0]) + (accel[1] * accel[1]) +
                             (accel[2] * accel[2]));
  if (isfinite(a_norm) && (a_norm > 1e-3f) &&
      (fabsf(a_norm - BMI088_GRAVITY_MPS2) < IMU_ACCEL_GATE_MPS2)) {
    const float inv_a = 1.0f / a_norm;
    const float ax = accel[0] * inv_a;
    const float ay = accel[1] * inv_a;
    const float az = accel[2] * inv_a;

    /* 机体坐标系下的预测单位重力向量 R(q)^T * [0, 0, 1]^T */
    const float q0 = q[0];
    const float q1 = q[1];
    const float q2 = q[2];
    const float q3 = q[3];
    const float vx = 2.0f * ((q1 * q3) - (q0 * q2));
    const float vy = 2.0f * ((q0 * q1) + (q2 * q3));
    const float vz = (q0 * q0) - (q1 * q1) - (q2 * q2) + (q3 * q3);

    /* 测量重力与预测重力的叉乘误差 */
    const float ex = (ay * vz) - (az * vy);
    const float ey = (az * vx) - (ax * vz);
    const float ez = (ax * vy) - (ay * vx);

    self->ahrs_integral_fb_[0] += IMU_MAHONY_TWO_KI * ex * dt_s;
    self->ahrs_integral_fb_[1] += IMU_MAHONY_TWO_KI * ey * dt_s;
    self->ahrs_integral_fb_[2] += IMU_MAHONY_TWO_KI * ez * dt_s;
    clampf(&self->ahrs_integral_fb_[0], -IMU_MAHONY_INT_LIMIT,
           IMU_MAHONY_INT_LIMIT);
    clampf(&self->ahrs_integral_fb_[1], -IMU_MAHONY_INT_LIMIT,
           IMU_MAHONY_INT_LIMIT);
    clampf(&self->ahrs_integral_fb_[2], -IMU_MAHONY_INT_LIMIT,
           IMU_MAHONY_INT_LIMIT);

    gx += (IMU_MAHONY_TWO_KP * ex) + self->ahrs_integral_fb_[0];
    gy += (IMU_MAHONY_TWO_KP * ey) + self->ahrs_integral_fb_[1];
    gz += (IMU_MAHONY_TWO_KP * ez) + self->ahrs_integral_fb_[2];
  }

  /* 一阶四元数微分更新 q <- q + 0.5 * (q ⊗ [0, g]) * dt */
  const float half_dt = 0.5f * dt_s;
  const float q0 = q[0];
  const float q1 = q[1];
  const float q2 = q[2];
  const float q3 = q[3];

  q[0] = q0 + ((-q1 * gx - q2 * gy - q3 * gz) * half_dt);
  q[1] = q1 + ((q0 * gx + q2 * gz - q3 * gy) * half_dt);
  q[2] = q2 + ((q0 * gy - q1 * gz + q3 * gx) * half_dt);
  q[3] = q3 + ((q0 * gz + q1 * gy - q2 * gx) * half_dt);

  const float q_norm_sq =
      (q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]);
  if (isfinite(q_norm_sq) && (q_norm_sq > 1e-6f)) {
    const float inv_q = 1.0f / sqrtf(q_norm_sq);
    q[0] *= inv_q;
    q[1] *= inv_q;
    q[2] *= inv_q;
    q[3] *= inv_q;
  } else {
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
  }
}

static void imu_onboard_quat_to_euler_deg(const float q[4], float *roll_deg,
                                          float *pitch_deg, float *yaw_deg) {
  const float w = q[0];
  const float x = q[1];
  const float y = q[2];
  const float z = q[3];

  const float roll_rad =
      atan2f(2.0f * ((w * x) + (y * z)), 1.0f - (2.0f * ((x * x) + (y * y))));
  float sinp = 2.0f * ((w * y) - (z * x));
  clampf(&sinp, -1.0f, 1.0f);
  const float pitch_rad = asinf(sinp);
  const float yaw_rad =
      atan2f(2.0f * ((w * z) + (x * y)), 1.0f - (2.0f * ((y * y) + (z * z))));

  *roll_deg = roll_rad * BMI088_RAD_TO_DEG;
  *pitch_deg = pitch_rad * BMI088_RAD_TO_DEG;
  *yaw_deg = yaw_rad * BMI088_RAD_TO_DEG;
}

err_t imu_onboard_init(IMUOnboard_t *self, SPI_HandleTypeDef *hspi,
                       TIM_HandleTypeDef *heater_htim,
                       uint32_t heater_channel) {
  if ((self == NULL) || (hspi == NULL)) {
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  self->heater_htim_ = heater_htim;
  self->heater_channel_ = heater_channel;
  self->heater_target_c_ = IMU_ONBOARD_TARGET_TEMP_C;
  self->data_.q[0] = 1.0f;

  self->init_error_ = bmi088_init(&self->dev_, hspi);
  if (self->init_error_ != OK) {
    imu_onboard_emergency_heater_off();
    return self->init_error_;
  }

#if (IMU_ONBOARD_HEATER_ENABLE != 0u)
  if (self->heater_htim_ != NULL) {
    if (HAL_TIM_PWM_Start(self->heater_htim_, self->heater_channel_) ==
        HAL_OK) {
      self->heater_enabled_ = true;
      imu_onboard_set_heater_ccr(self, 0u);
    }
  }
#else
  imu_onboard_emergency_heater_off();
#endif

  imu_onboard_reset_calibration(self);
  self->dwt_last_cnt_ = DWT->CYCCNT;
  return OK;
}

void imu_onboard_request_recalibrate(IMUOnboard_t *self) {
  if (self == NULL) {
    return;
  }
  self->recal_requested_ = true;
}

err_t imu_onboard_update(IMUOnboard_t *self) {
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->init_error_ != OK) {
    return self->init_error_;
  }

  if (self->recal_requested_) {
    self->recal_requested_ = false;
    imu_onboard_reset_calibration(self);
  }

  const bool read_temp = (self->temp_div_cnt_ == 0u);
  self->temp_div_cnt_ = (self->temp_div_cnt_ + 1u) % IMU_TEMP_READ_DIVIDER;

  bmi088_raw_sample_t raw;
  const err_t status = bmi088_read_sample(&self->dev_, &raw, read_temp);
  if (status != OK) {
    self->spi_err_count_++;
    const uint32_t now_ms = HAL_GetTick();
    if ((uint32_t)(now_ms - self->last_update_ms_) > IMU_ONBOARD_OFFLINE_MS) {
      imu_onboard_set_heater_ccr(self, 0u);
      taskENTER_CRITICAL();
      self->online_ = false;
      taskEXIT_CRITICAL();
    }
    return status;
  }

  float dt_s = DWT_GetDeltaT(&self->dwt_last_cnt_);
  if (!isfinite(dt_s) || (dt_s < 0.0002f) || (dt_s > 0.02f)) {
    dt_s = 0.001f;
  }

  if (raw.temp_valid) {
    imu_onboard_update_heater(self, raw.temp_c,
                              dt_s * (float)IMU_TEMP_READ_DIVIDER);
  }

  /*
   * 两阶段陀螺仪零偏校准：
   * - 阶段 1（开机初校）：快速收敛保证上电即用；
   * - 阶段 2（恒温精校）：待 PF6 恒温稳定在 45°C ± 1.5°C 持续 2 s 后，
   *   在静止无晃动窗口内自动刷新高精度零偏，消除冷机温漂误差。
   */
  if (!self->calibrated_) {
    self->cal_total_cnt_++;
    if (imu_onboard_accumulate_cal(self, raw.gyro, IMU_CAL_GYRO_STILL_RAD_S)) {
      const float inv_n = 1.0f / (float)self->cal_good_cnt_;
      self->gyro_bias_[0] = self->cal_sum_[0] * inv_n;
      self->gyro_bias_[1] = self->cal_sum_[1] * inv_n;
      self->gyro_bias_[2] = self->cal_sum_[2] * inv_n;
      self->calibrated_ = true;
      if (!self->heater_enabled_ || self->temp_settled_) {
        self->thermal_calibrated_ = true;
      }
      imu_onboard_reset_cal_window(self);
    } else if (self->cal_total_cnt_ >= IMU_ONBOARD_CAL_MAX_TICKS) {
      if (self->cal_good_cnt_ >= 50u) {
        const float inv_n = 1.0f / (float)self->cal_good_cnt_;
        self->gyro_bias_[0] = self->cal_sum_[0] * inv_n;
        self->gyro_bias_[1] = self->cal_sum_[1] * inv_n;
        self->gyro_bias_[2] = self->cal_sum_[2] * inv_n;
      }
      self->calibrated_ = true;
      imu_onboard_reset_cal_window(self);
    }
  } else if (self->heater_enabled_ && self->temp_settled_ &&
             !self->thermal_calibrated_) {
    if (imu_onboard_accumulate_cal(self, raw.gyro,
                                   IMU_CAL_THERMAL_STILL_RAD_S)) {
      const float inv_n = 1.0f / (float)self->cal_good_cnt_;
      self->gyro_bias_[0] = self->cal_sum_[0] * inv_n;
      self->gyro_bias_[1] = self->cal_sum_[1] * inv_n;
      self->gyro_bias_[2] = self->cal_sum_[2] * inv_n;
      self->thermal_calibrated_ = true;
      imu_onboard_reset_cal_window(self);
    }
  }

  const float corr_gyro[3] = {
      raw.gyro[0] - self->gyro_bias_[0],
      raw.gyro[1] - self->gyro_bias_[1],
      raw.gyro[2] - self->gyro_bias_[2],
  };

  float q_next[4];
  memcpy(q_next, self->data_.q, sizeof(q_next));

  if (!self->ahrs_initialized_) {
    imu_onboard_align_from_accel(raw.accel, q_next);
    self->ahrs_integral_fb_[0] = 0.0f;
    self->ahrs_integral_fb_[1] = 0.0f;
    self->ahrs_integral_fb_[2] = 0.0f;
    self->yaw_round_count_ = 0;
    self->prev_yaw_deg_ = 0.0f;
    self->ahrs_initialized_ = true;
  } else {
    imu_onboard_mahony_step(self, corr_gyro, raw.accel, dt_s, q_next);
  }

  float roll_deg = 0.0f;
  float pitch_deg = 0.0f;
  float yaw_deg = 0.0f;
  imu_onboard_quat_to_euler_deg(q_next, &roll_deg, &pitch_deg, &yaw_deg);

  const float yaw_delta = yaw_deg - self->prev_yaw_deg_;
  if (yaw_delta > 180.0f) {
    self->yaw_round_count_--;
  } else if (yaw_delta < -180.0f) {
    self->yaw_round_count_++;
  }
  self->prev_yaw_deg_ = yaw_deg;
  const float yaw_total = ((float)self->yaw_round_count_ * 360.0f) + yaw_deg;

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  self->data_.accel[0] = raw.accel[0];
  self->data_.accel[1] = raw.accel[1];
  self->data_.accel[2] = raw.accel[2];
  self->data_.gyro[0] = corr_gyro[0];
  self->data_.gyro[1] = corr_gyro[1];
  self->data_.gyro[2] = corr_gyro[2];
  memcpy(self->data_.q, q_next, sizeof(q_next));
  self->data_.roll = roll_deg;
  self->data_.pitch = pitch_deg;
  self->data_.yaw = yaw_deg;
  self->data_.yaw_total = yaw_total;
  if (raw.temp_valid) {
    self->data_.temp_c = raw.temp_c;
  }
  self->last_update_ms_ = now_ms;
  self->sample_count_++;
  self->online_ = true;
  taskEXIT_CRITICAL();

  return OK;
}

bool imu_onboard_get_snapshot(const IMUOnboard_t *self,
                              imu_onboard_snapshot_t *out) {
  if ((self == NULL) || (out == NULL)) {
    return false;
  }

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  const bool fresh =
      self->online_ &&
      ((uint32_t)(now_ms - self->last_update_ms_) <= IMU_ONBOARD_OFFLINE_MS);
  out->online = fresh;
  out->calibrated = self->calibrated_;
  out->thermal_calibrated = self->thermal_calibrated_;
  out->temp_settled = self->temp_settled_;
  out->quat_valid = fresh && self->ahrs_initialized_;
  out->last_update_ms = self->last_update_ms_;
  out->sample_count = self->sample_count_;
  out->spi_err_count = self->spi_err_count_;
  out->heater_ccr = self->heater_ccr_;
  out->data = self->data_;
  taskEXIT_CRITICAL();

  return out->quat_valid;
}
