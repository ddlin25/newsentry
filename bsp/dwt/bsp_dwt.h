#pragma once

#include <stdint.h>

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

//! DWT 软件时间轴拆分结果。
typedef struct {
  uint32_t s;   //! 秒计数
  uint16_t ms;  //! 当前秒内的毫秒余数
  uint16_t us;  //! 当前毫秒内的微秒余数
} DWT_Time_t;

//! 初始化 DWT CYCCNT；CPU_Freq_mHz 为 0 时自动读取 SystemCoreClock。
void DWT_Init(uint32_t CPU_Freq_mHz);

//! 获取两次调用之间的时间间隔（秒），并更新 *cnt_last。
float DWT_GetDeltaT(uint32_t* cnt_last);

//! 获取两次调用之间的高精度时间间隔（秒），并更新 *cnt_last。
double DWT_GetDeltaT64(uint32_t* cnt_last);

//! 获取初始化以来的时间轴（秒 / 毫秒 / 微秒）。
float DWT_GetTimeline_s(void);
float DWT_GetTimeline_ms(void);
uint64_t DWT_GetTimeline_us(void);

//! DWT 忙等待延时（秒），可在临界区或关中断期间使用。
void DWT_Delay(float Delay);

//! 更新软件 64 位时间轴。
void DWT_SysTimeUpdate(void);

#ifdef __cplusplus
}
#endif
