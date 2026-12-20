/**
 * @file gimbal_task.h
 * @brief 云台控制任务头文件（底层框架骨架）
 */
#pragma once

#include "comp_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 云台任务状态
 */
extern volatile err_t gimbal_status;

/**
 * @brief 云台任务入口函数（2 ms 偶数 tick 对齐骨架，与发射任务错开 1 ms）
 * @param argument FreeRTOS 任务参数（未使用）
 */
void gimbal_task(void *argument);

#ifdef __cplusplus
}
#endif
