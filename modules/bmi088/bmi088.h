#pragma once

/**
 * @file bmi088.h
 * @brief RM 开发板 C 型板载 BMI088 SPI1 底层驱动（加速度计 ±6g 1600Hz + 陀螺仪 ±2000°/s 1000Hz）
 */

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"
#include "main.h"
#include "spi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  SPI_HandleTypeDef *hspi;
  GPIO_TypeDef *cs_accel_port;
  uint16_t cs_accel_pin;
  GPIO_TypeDef *cs_gyro_port;
  uint16_t cs_gyro_pin;
  float accel_scale;
  float gyro_scale;
  bool initialized;
} bmi088_t;

typedef struct {
  float accel[3]; /*!< 加速度 (m/s^2)，[0]=x, [1]=y, [2]=z */
  float gyro[3];  /*!< 角速度 (rad/s)，[0]=x, [1]=y, [2]=z */
  float temp_c;   /*!< 芯片温度 (°C) */
  bool temp_valid;
} bmi088_raw_sample_t;

//! 初始化 BMI088 硬件（默认绑定 C 板 CS1_ACCEL=PA4, CS1_GYRO=PB0）。
err_t bmi088_init(bmi088_t *dev, SPI_HandleTypeDef *hspi);

//! 一次性读取 BMI088 加速度、角速度与片上温度（可选跳过温度以降低 SPI 占用）。
err_t bmi088_read_sample(bmi088_t *dev, bmi088_raw_sample_t *sample,
                         bool read_temp);

//! 单独读取 BMI088 片上温度 (°C)。
err_t bmi088_read_temp(bmi088_t *dev, float *temp_c);

#ifdef __cplusplus
}
#endif
