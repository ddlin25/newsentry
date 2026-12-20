#pragma once

/**
 * @file comp_def.h
 * @brief 组件通用定义：FreeRTOS 任务通知信号位
 */

#ifdef __cplusplus
extern "C" {
#endif

// ==================== FreeRTOS 任务通知信号位定义 ====================
// ISR 收到数据后通知任务解析的信号位，每个模块占用独立 bit 位。

#define SIGNAL_VT13_RAW_READY   (1u << 6)   //! VT13 模块：ISR 收到完整帧后通知任务解析
#define SIGNAL_VT13_RAW_REDY    SIGNAL_VT13_RAW_READY  //! 兼容旧宏名

#define SIGNAL_DR16_RAW_READY   (1u << 7)   //! DR16 模块：ISR 收到完整帧后通知任务解析
#define SIGNAL_DR16_RAW_REDY    SIGNAL_DR16_RAW_READY  //! 兼容旧宏名

#define SIGNAL_IMU485_RAW_READY (1u << 9)   //! 备用：IMU485 模块通知位（当前默认未启用）
#define SIGNAL_IMUCAN_RAW_READY (1u << 11)  //! CAN IMU 模块：ISR 收到数据帧后通知任务解析
#define SIGNAL_VISION_RAW_READY (1u << 12)  //! Vision 模块：ISR 收到字节后通知任务解析

#ifdef __cplusplus
}
#endif
