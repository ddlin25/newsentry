#pragma once

#include "vision_link.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 全局视觉通信对象指针，供云台/底盘等业务模块经 Vision_GetSnapshot() / Vision_GetNavSnapshot() 只读获取目标快照。
extern Vision_t *vision;

//! FreeRTOS 中视觉通信任务入口（USB_OTG_FS CDC 双向收发）。
void vision_task(void *argument);

#ifdef __cplusplus
}
#endif
