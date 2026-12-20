#pragma once

#include "imu_onboard.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 全局板载 BMI088 主 IMU 对象指针（头部/云台 INS，视觉与云台读取源）。
extern IMUOnboard_t *imu_onboard;

//! 获取板载主 IMU 对象指针（未就绪时可能返回 NULL）。
IMUOnboard_t *imu_onboard_task_get(void);

//! FreeRTOS 板载陀螺仪任务入口（1 kHz 周期，SPI1 + TIM10_CH1 恒温 + 6 轴 Mahony）。
void imu_onboard_task(void *argument);

#ifdef __cplusplus
}
#endif
