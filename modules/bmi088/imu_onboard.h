#pragma once

/**
 * @file imu_onboard.h
 * @brief RM 开发板 C 型板载主 IMU（头部/云台 INS）：
 *        BMI088 SPI1 + 两阶段零偏校准（开机初校 + 恒温稳定后精校）+ 6 轴 Mahony 姿态解算 + TIM10_CH1 恒温保护
 *
 * 坐标系与单位约定（与原头部 CAN IMU 及视觉协议保持一致）：
 * - accel[3]：m/s^2（静止朝上时 accel[2] ≈ +9.81）
 * - gyro[3]：rad/s（已扣除零偏）
 * - q[4]：单位四元数 (w, x, y, z)
 * - roll / pitch / yaw：ZYX 欧拉角，单位 度 (°)
 * - yaw_total：跨 ±180° 连续展开的累计航向角，单位 度 (°)
 *
 * 调试提示：如需长时间停在 GDB 断点单步调试，可将 IMU_ONBOARD_HEATER_ENABLE 暂设为 0，
 * 避免 CPU 暂停期间 TIM10_CH1 维持高电平持续加热。
 */

#include <stdbool.h>
#include <stdint.h>

#include "bmi088.h"
#include "comp_cmd.h"
#include "tim.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef IMU_ONBOARD_HEATER_ENABLE
#define IMU_ONBOARD_HEATER_ENABLE      (1u)    /*!< 1=启用 PF6(TIM10_CH1) 恒温加热；长断点调试可设 0 */
#endif

#define IMU_ONBOARD_TARGET_TEMP_C      (45.0f) /*!< BMI088 恒温目标温度 (°C，推荐 40~45°C) */
#define IMU_ONBOARD_TEMP_STABLE_BAND_C (1.5f)  /*!< 恒温收敛判定带宽 (±1.5°C) */
#define IMU_ONBOARD_TEMP_STABLE_MS     (2000u) /*!< 连续稳定该时长后自动执行恒温精校 */
#define IMU_ONBOARD_OFFLINE_MS         (50u)   /*!< 超过该时间未更新视为离线 */
#define IMU_ONBOARD_CAL_SAMPLES        (500u)  /*!< 静止零偏采集样本数（1 kHz 下约 0.5 s） */
#define IMU_ONBOARD_CAL_MAX_TICKS      (1500u) /*!< 开机初校最大等待周期（防止晃动卡死启动） */

typedef struct {
  float accel[3];  /*!< m/s^2 */
  float gyro[3];   /*!< rad/s（去零偏后） */
  float q[4];      /*!< 单位四元数 (w, x, y, z) */
  float roll;      /*!< 度 (°)，[-180, 180] */
  float pitch;     /*!< 度 (°)，[-90, 90] */
  float yaw;       /*!< 度 (°)，[-180, 180] */
  float yaw_total; /*!< 连续累计 yaw，度 (°) */
  float temp_c;    /*!< 芯片温度 (°C) */
} imu_onboard_data_t;

typedef struct {
  imu_onboard_data_t data;
  bool online;
  bool calibrated;          /*!< true 表示至少完成开机初校 */
  bool thermal_calibrated;  /*!< true 表示已完成恒温稳定后的高精度零偏校准 */
  bool temp_settled;        /*!< true 表示芯片温度已稳定在目标带宽内 */
  bool quat_valid;
  uint32_t last_update_ms;
  uint32_t sample_count;
  uint32_t spi_err_count;
  uint16_t heater_ccr;
} imu_onboard_snapshot_t;

typedef struct {
  bmi088_t dev_;
  TIM_HandleTypeDef *heater_htim_;
  uint32_t heater_channel_;
  float heater_target_c_;
  float heater_integral_;
  uint16_t heater_ccr_;
  bool heater_enabled_;

  imu_onboard_data_t data_;
  float gyro_bias_[3];
  float ahrs_integral_fb_[3];
  float prev_yaw_deg_;
  int32_t yaw_round_count_;
  uint32_t dwt_last_cnt_;
  uint32_t temp_div_cnt_;

  /* 恒温收敛与两阶段零偏校准状态 */
  uint32_t temp_stable_ms_;
  bool temp_settled_;
  bool calibrated_;
  bool thermal_calibrated_;
  bool ahrs_initialized_;
  volatile bool recal_requested_;
  uint32_t cal_good_cnt_;
  uint32_t cal_total_cnt_;
  float cal_sum_[3];
  float cal_min_[3];
  float cal_max_[3];

  /* 运行状态与统计 */
  err_t init_error_;
  bool online_;
  uint32_t last_update_ms_;
  uint32_t sample_count_;
  uint32_t spi_err_count_;
} IMUOnboard_t;

//! 初始化板载 BMI088、姿态解算器与 TIM10_CH1 恒温加热 PWM（heater_htim 可传 NULL 禁用加热）。
err_t imu_onboard_init(IMUOnboard_t *self, SPI_HandleTypeDef *hspi,
                       TIM_HandleTypeDef *heater_htim, uint32_t heater_channel);

//! 1 kHz 周期更新入口：读取 BMI088、推进零偏校准/Mahony 姿态解算与温度闭环控制。
err_t imu_onboard_update(IMUOnboard_t *self);

//! 强制关闭板载 IMU 加热 PWM（供故障钩子/异常停机调用，防止加热器常高干烧）。
void imu_onboard_emergency_heater_off(void);

//! 请求重新执行一次静态零偏校准（需保持静止约 0.5 s）。
void imu_onboard_request_recalibrate(IMUOnboard_t *self);

//! 临界区原子读取板载 IMU 快照；返回当前是否在线且姿态有效。
bool imu_onboard_get_snapshot(const IMUOnboard_t *self,
                              imu_onboard_snapshot_t *out);

#ifdef __cplusplus
}
#endif
