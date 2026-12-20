#include "bmi088.h"

#include <string.h>

#include "FreeRTOS.h"
#include "bmi088_reg.h"
#include "bsp_dwt.h"
#include "task.h"

#define BMI088_SPI_TIMEOUT_MS   (5u)
#define BMI088_INIT_RETRY_COUNT (3u)
#define BMI088_ACC_INTER_OP_S   (5e-6f) /* Active 模式写/读间隔 >= 2 us */

static void bmi088_delay_ms(uint32_t ms) {
  if (ms == 0u) {
    return;
  }
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
    vTaskDelay(pdMS_TO_TICKS(ms));
  } else {
    HAL_Delay(ms);
  }
}

static inline void bmi088_cs_all_high(const bmi088_t *dev) {
  HAL_GPIO_WritePin(dev->cs_accel_port, dev->cs_accel_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(dev->cs_gyro_port, dev->cs_gyro_pin, GPIO_PIN_SET);
}

static err_t bmi088_acc_write_reg(const bmi088_t *dev, uint8_t reg,
                                  uint8_t val) {
  uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), val};
  uint8_t rx[2] = {0};

  bmi088_cs_all_high(dev);
  HAL_GPIO_WritePin(dev->cs_accel_port, dev->cs_accel_pin, GPIO_PIN_RESET);
  const HAL_StatusTypeDef st =
      HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 2u, BMI088_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(dev->cs_accel_port, dev->cs_accel_pin, GPIO_PIN_SET);
  DWT_Delay(BMI088_ACC_INTER_OP_S);
  return (st == HAL_OK) ? OK : FAILED;
}

static err_t bmi088_acc_read_regs(const bmi088_t *dev, uint8_t reg,
                                  uint8_t *buf, uint16_t len) {
  if ((buf == NULL) || (len == 0u) || (len > 8u)) {
    return ARG_ERR;
  }

  /* BMI088 加速度计 SPI 读：第 0 字节为寄存器地址，第 1 字节为 dummy，第 2 字节起为数据。 */
  uint8_t tx[10] = {0};
  uint8_t rx[10] = {0};
  tx[0] = (uint8_t)(reg | 0x80u);

  bmi088_cs_all_high(dev);
  HAL_GPIO_WritePin(dev->cs_accel_port, dev->cs_accel_pin, GPIO_PIN_RESET);
  const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(
      dev->hspi, tx, rx, (uint16_t)(len + 2u), BMI088_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(dev->cs_accel_port, dev->cs_accel_pin, GPIO_PIN_SET);
  DWT_Delay(BMI088_ACC_INTER_OP_S);

  if (st != HAL_OK) {
    return FAILED;
  }
  memcpy(buf, &rx[2], len);
  return OK;
}

static err_t bmi088_gyro_write_reg(const bmi088_t *dev, uint8_t reg,
                                   uint8_t val) {
  uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), val};
  uint8_t rx[2] = {0};

  bmi088_cs_all_high(dev);
  HAL_GPIO_WritePin(dev->cs_gyro_port, dev->cs_gyro_pin, GPIO_PIN_RESET);
  const HAL_StatusTypeDef st =
      HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 2u, BMI088_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(dev->cs_gyro_port, dev->cs_gyro_pin, GPIO_PIN_SET);
  DWT_Delay(BMI088_ACC_INTER_OP_S);
  return (st == HAL_OK) ? OK : FAILED;
}

static err_t bmi088_gyro_read_regs(const bmi088_t *dev, uint8_t reg,
                                   uint8_t *buf, uint16_t len) {
  if ((buf == NULL) || (len == 0u) || (len > 8u)) {
    return ARG_ERR;
  }

  /* BMI088 陀螺仪 SPI 读：无 dummy 字节，第 1 字节起即为有效数据。 */
  uint8_t tx[9] = {0};
  uint8_t rx[9] = {0};
  tx[0] = (uint8_t)(reg | 0x80u);

  bmi088_cs_all_high(dev);
  HAL_GPIO_WritePin(dev->cs_gyro_port, dev->cs_gyro_pin, GPIO_PIN_RESET);
  const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(
      dev->hspi, tx, rx, (uint16_t)(len + 1u), BMI088_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(dev->cs_gyro_port, dev->cs_gyro_pin, GPIO_PIN_SET);
  DWT_Delay(BMI088_ACC_INTER_OP_S);

  if (st != HAL_OK) {
    return FAILED;
  }
  memcpy(buf, &rx[1], len);
  return OK;
}

static err_t bmi088_init_accel(bmi088_t *dev) {
  uint8_t id = 0u;

  /* 1. 产生 CS 上升沿将加速度计从上电默认 I2C 模式切入 SPI 模式。 */
  (void)bmi088_acc_read_regs(dev, BMI088_ACC_CHIP_ID_REG, &id, 1u);
  bmi088_delay_ms(1u);

  /* 2. 软复位后加速度计会退回 I2C 模式，需再次做一次哑读切回 SPI。 */
  if (bmi088_acc_write_reg(dev, BMI088_ACC_SOFTRESET_REG,
                           BMI088_ACC_SOFTRESET_CMD) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(5u);

  (void)bmi088_acc_read_regs(dev, BMI088_ACC_CHIP_ID_REG, &id, 1u);
  bmi088_delay_ms(1u);

  id = 0u;
  for (uint8_t attempt = 0u; attempt < BMI088_INIT_RETRY_COUNT; ++attempt) {
    if ((bmi088_acc_read_regs(dev, BMI088_ACC_CHIP_ID_REG, &id, 1u) == OK) &&
        (id == BMI088_ACC_CHIP_ID_VALUE)) {
      break;
    }
    bmi088_delay_ms(2u);
  }
  if (id != BMI088_ACC_CHIP_ID_VALUE) {
    return NOT_FOUND;
  }

  /* 3. 退出休眠并使能加速度计（手册要求上电后至少等待 5 ms，这里留 50 ms 余量）。 */
  if (bmi088_acc_write_reg(dev, BMI088_ACC_PWR_CONF_REG,
                           BMI088_ACC_PWR_ACTIVE) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(2u);

  if (bmi088_acc_write_reg(dev, BMI088_ACC_PWR_CTRL_REG,
                           BMI088_ACC_PWR_ENABLE) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(50u);

  /* 4. 配置 1600 Hz 正常滤波与 ±6g 量程，并回读核验。 */
  uint8_t readback = 0u;
  if (bmi088_acc_write_reg(dev, BMI088_ACC_CONF_REG,
                           BMI088_ACC_CONF_NORMAL_1600HZ) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(1u);
  if ((bmi088_acc_read_regs(dev, BMI088_ACC_CONF_REG, &readback, 1u) != OK) ||
      (readback != BMI088_ACC_CONF_NORMAL_1600HZ)) {
    return CHECK_ERR;
  }

  if (bmi088_acc_write_reg(dev, BMI088_ACC_RANGE_REG, BMI088_ACC_RANGE_6G) !=
      OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(1u);
  if ((bmi088_acc_read_regs(dev, BMI088_ACC_RANGE_REG, &readback, 1u) != OK) ||
      ((readback & 0x03u) != BMI088_ACC_RANGE_6G)) {
    return CHECK_ERR;
  }

  dev->accel_scale = BMI088_ACC_6G_SEN;
  return OK;
}

static err_t bmi088_init_gyro(bmi088_t *dev) {
  uint8_t id = 0u;

  (void)bmi088_gyro_read_regs(dev, BMI088_GYRO_CHIP_ID_REG, &id, 1u);
  bmi088_delay_ms(1u);

  /* 软复位陀螺仪（手册要求至少等待 30 ms）。 */
  if (bmi088_gyro_write_reg(dev, BMI088_GYRO_SOFTRESET_REG,
                            BMI088_GYRO_SOFTRESET_CMD) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(40u);

  id = 0u;
  for (uint8_t attempt = 0u; attempt < BMI088_INIT_RETRY_COUNT; ++attempt) {
    if ((bmi088_gyro_read_regs(dev, BMI088_GYRO_CHIP_ID_REG, &id, 1u) == OK) &&
        (id == BMI088_GYRO_CHIP_ID_VALUE)) {
      break;
    }
    bmi088_delay_ms(2u);
  }
  if (id != BMI088_GYRO_CHIP_ID_VALUE) {
    return NOT_FOUND;
  }

  uint8_t readback = 0u;
  if (bmi088_gyro_write_reg(dev, BMI088_GYRO_LPM1_REG,
                            BMI088_GYRO_LPM1_NORMAL) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(1u);
  if ((bmi088_gyro_read_regs(dev, BMI088_GYRO_LPM1_REG, &readback, 1u) != OK) ||
      (readback != BMI088_GYRO_LPM1_NORMAL)) {
    return CHECK_ERR;
  }

  if (bmi088_gyro_write_reg(dev, BMI088_GYRO_RANGE_REG,
                            BMI088_GYRO_RANGE_2000DPS) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(1u);
  if ((bmi088_gyro_read_regs(dev, BMI088_GYRO_RANGE_REG, &readback, 1u) !=
       OK) ||
      ((readback & 0x07u) != BMI088_GYRO_RANGE_2000DPS)) {
    return CHECK_ERR;
  }

  if (bmi088_gyro_write_reg(dev, BMI088_GYRO_BANDWIDTH_REG,
                            BMI088_GYRO_BW_1000HZ_116HZ) != OK) {
    return INIT_ERR;
  }
  bmi088_delay_ms(1u);
  if ((bmi088_gyro_read_regs(dev, BMI088_GYRO_BANDWIDTH_REG, &readback, 1u) !=
       OK) ||
      ((readback & BMI088_GYRO_BW_MASK) !=
       (BMI088_GYRO_BW_1000HZ_116HZ & BMI088_GYRO_BW_MASK))) {
    return CHECK_ERR;
  }

  dev->gyro_scale = BMI088_GYRO_2000DPS_SEN;
  return OK;
}

err_t bmi088_init(bmi088_t *dev, SPI_HandleTypeDef *hspi) {
  if ((dev == NULL) || (hspi == NULL)) {
    return PTR_NULL;
  }

  memset(dev, 0, sizeof(*dev));
  dev->hspi = hspi;
  dev->cs_accel_port = CS1_ACCEL_GPIO_Port;
  dev->cs_accel_pin = CS1_ACCEL_Pin;
  dev->cs_gyro_port = CS1_GYRO_GPIO_Port;
  dev->cs_gyro_pin = CS1_GYRO_Pin;
  bmi088_cs_all_high(dev);

  err_t status = bmi088_init_accel(dev);
  if (status != OK) {
    return status;
  }

  status = bmi088_init_gyro(dev);
  if (status != OK) {
    return status;
  }

  dev->initialized = true;
  return OK;
}

err_t bmi088_read_temp(bmi088_t *dev, float *temp_c) {
  if ((dev == NULL) || (temp_c == NULL)) {
    return PTR_NULL;
  }
  if (!dev->initialized) {
    return STATE_ERR;
  }

  uint8_t buf[2] = {0};
  const err_t status =
      bmi088_acc_read_regs(dev, BMI088_ACC_TEMP_MSB_REG, buf, 2u);
  if (status != OK) {
    return status;
  }

  /* 温度寄存器尚未刷新时 MSB 为 0x80（对应 -1024，非法标志）。 */
  if (buf[0] == 0x80u) {
    return NO_RESPONSE;
  }

  const uint16_t raw_u11 =
      (uint16_t)(((uint16_t)buf[0] << 3u) | ((uint16_t)buf[1] >> 5u));
  const int16_t raw_s11 = (raw_u11 > 1023u)
                              ? (int16_t)((int32_t)raw_u11 - 2048)
                              : (int16_t)raw_u11;
  *temp_c = ((float)raw_s11 * BMI088_TEMP_FACTOR) + BMI088_TEMP_OFFSET;
  return OK;
}

err_t bmi088_read_sample(bmi088_t *dev, bmi088_raw_sample_t *sample,
                         bool read_temp) {
  if ((dev == NULL) || (sample == NULL)) {
    return PTR_NULL;
  }
  if (!dev->initialized) {
    return STATE_ERR;
  }

  uint8_t acc_buf[6] = {0};
  uint8_t gyro_buf[6] = {0};

  err_t status = bmi088_acc_read_regs(dev, BMI088_ACC_X_LSB_REG, acc_buf, 6u);
  if (status != OK) {
    return status;
  }

  status = bmi088_gyro_read_regs(dev, BMI088_GYRO_X_LSB_REG, gyro_buf, 6u);
  if (status != OK) {
    return status;
  }

  const int16_t ax = (int16_t)((uint16_t)acc_buf[0] | ((uint16_t)acc_buf[1] << 8u));
  const int16_t ay = (int16_t)((uint16_t)acc_buf[2] | ((uint16_t)acc_buf[3] << 8u));
  const int16_t az = (int16_t)((uint16_t)acc_buf[4] | ((uint16_t)acc_buf[5] << 8u));

  const int16_t gx = (int16_t)((uint16_t)gyro_buf[0] | ((uint16_t)gyro_buf[1] << 8u));
  const int16_t gy = (int16_t)((uint16_t)gyro_buf[2] | ((uint16_t)gyro_buf[3] << 8u));
  const int16_t gz = (int16_t)((uint16_t)gyro_buf[4] | ((uint16_t)gyro_buf[5] << 8u));

  sample->accel[0] = (float)ax * dev->accel_scale;
  sample->accel[1] = (float)ay * dev->accel_scale;
  sample->accel[2] = (float)az * dev->accel_scale;

  sample->gyro[0] = (float)gx * dev->gyro_scale;
  sample->gyro[1] = (float)gy * dev->gyro_scale;
  sample->gyro[2] = (float)gz * dev->gyro_scale;

  if (read_temp) {
    float temp = 0.0f;
    if (bmi088_read_temp(dev, &temp) == OK) {
      sample->temp_c = temp;
      sample->temp_valid = true;
    } else {
      sample->temp_valid = false;
    }
  } else {
    sample->temp_valid = false;
  }

  return OK;
}
