#pragma once

/**
 * @file bmi088_reg.h
 * @brief Bosch BMI088 加速度计与陀螺仪寄存器地址及量程常量定义
 */

#include <stdint.h>

/* ==================== Accelerometer 寄存器（SPI 读带 1 字节 dummy） ==================== */
#define BMI088_ACC_CHIP_ID_REG        (0x00u)
#define BMI088_ACC_CHIP_ID_VALUE      (0x1Eu)
#define BMI088_ACC_ERR_REG            (0x02u)
#define BMI088_ACC_STATUS_REG         (0x03u)
#define BMI088_ACC_X_LSB_REG          (0x12u) /* 连续 6 字节：X/Y/Z LSB+MSB */
#define BMI088_ACC_TEMP_MSB_REG       (0x22u) /* 连续 2 字节：11-bit 有符号温度 */
#define BMI088_ACC_CONF_REG           (0x40u)
#define BMI088_ACC_RANGE_REG          (0x41u)
#define BMI088_ACC_PWR_CONF_REG       (0x7Cu)
#define BMI088_ACC_PWR_CTRL_REG       (0x7Du)
#define BMI088_ACC_SOFTRESET_REG      (0x7Eu)

#define BMI088_ACC_SOFTRESET_CMD      (0xB6u)
#define BMI088_ACC_PWR_ACTIVE         (0x00u)
#define BMI088_ACC_PWR_ENABLE         (0x04u)

/* ACC_CONF: BWP=Normal (0x0A << 4) | ODR=1600Hz (0x0C) */
#define BMI088_ACC_CONF_NORMAL_1600HZ (0xACu)

/* ACC_RANGE: 0x00=±3g, 0x01=±6g, 0x02=±12g, 0x03=±24g */
#define BMI088_ACC_RANGE_3G           (0x00u)
#define BMI088_ACC_RANGE_6G           (0x01u)
#define BMI088_ACC_RANGE_12G          (0x02u)
#define BMI088_ACC_RANGE_24G          (0x03u)

/* ==================== Gyroscope 寄存器（SPI 读无 dummy 字节） ==================== */
#define BMI088_GYRO_CHIP_ID_REG       (0x00u)
#define BMI088_GYRO_CHIP_ID_VALUE     (0x0Fu)
#define BMI088_GYRO_X_LSB_REG         (0x02u) /* 连续 6 字节：X/Y/Z LSB+MSB */
#define BMI088_GYRO_RANGE_REG         (0x0Fu)
#define BMI088_GYRO_BANDWIDTH_REG     (0x10u)
#define BMI088_GYRO_LPM1_REG          (0x11u)
#define BMI088_GYRO_SOFTRESET_REG     (0x14u)

#define BMI088_GYRO_SOFTRESET_CMD     (0xB6u)
#define BMI088_GYRO_LPM1_NORMAL       (0x00u)

/* GYRO_RANGE: 0x00=±2000°/s, 0x01=±1000°/s, 0x02=±500°/s */
#define BMI088_GYRO_RANGE_2000DPS     (0x00u)
#define BMI088_GYRO_RANGE_1000DPS     (0x01u)
#define BMI088_GYRO_RANGE_500DPS      (0x02u)

/* GYRO_BANDWIDTH: 0x82 = ODR 1000Hz / BW 116Hz（bit7 读回恒为 1） */
#define BMI088_GYRO_BW_1000HZ_116HZ   (0x82u)
#define BMI088_GYRO_BW_MASK           (0x0Fu)

/* ==================== 物理换算系数 ==================== */
#define BMI088_GRAVITY_MPS2           (9.80665f)
#define BMI088_DEG_TO_RAD             (0.017453292519943295f)
#define BMI088_RAD_TO_DEG             (57.29577951308232f)

/* ±6g: (6.0 * 9.80665 / 32768.0) m/s^2 per LSB */
#define BMI088_ACC_6G_SEN             ((6.0f * BMI088_GRAVITY_MPS2) / 32768.0f)
/* ±2000°/s: (2000.0 / 32767.0) * (pi / 180) rad/s per LSB */
#define BMI088_GYRO_2000DPS_SEN       ((2000.0f / 32767.0f) * BMI088_DEG_TO_RAD)

#define BMI088_TEMP_FACTOR            (0.125f)
#define BMI088_TEMP_OFFSET            (23.0f)
