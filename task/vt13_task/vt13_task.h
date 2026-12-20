#pragma once

#include "vt13.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 全局 VT13 遥控器对象指针，供业务模块经 vt13_get_snapshot() 只读读取状态。
extern vt13_t *vt13;

//! FreeRTOS 中 VT13 遥控器任务入口（RM C 型板 USART1 PA9/PB7，921600 bps）。
void vt13_task(void *argument);

#ifdef __cplusplus
}
#endif
