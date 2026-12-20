#pragma once

#include "imu_rs485.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 备用：全局 RS485 IMU 设备对象指针（当前默认未编译/未创建任务）。
extern IMU485_t *imu_485_device;

//! 备用：FreeRTOS RS485 IMU 任务入口（需将 USART6 调回 2 Mbps 并在 CubeMX/CMake 启用）。
void imu_485_task(void *argument);

#ifdef __cplusplus
}
#endif
