#pragma once

#include "dr16.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 全局 DR16 对象指针，供其他业务模块经 DR16_GetSnapshot() 只读读取遥控器状态。
extern DR16_t *dr16;

//! FreeRTOS 中 DR16 遥控器任务入口（RM C 型板 USART3 PC10/PC11，100 kbps 9E1）。
void dr16_task(void *argument);

#ifdef __cplusplus
}
#endif
