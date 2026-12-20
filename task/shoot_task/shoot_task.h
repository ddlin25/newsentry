/**
 * @file shoot_task.h
 * @brief 发射控制任务头文件（底层框架骨架）
 */
#pragma once

#include "comp_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 发射任务状态
 */
extern volatile err_t shoot_status;

/**
 * @brief 发射任务入口函数（2 ms 奇数 tick 对齐骨架，与云台任务错开 1 ms）
 * @param argument FreeRTOS 任务参数（未使用）
 */
void shoot_task(void *argument);

#ifdef __cplusplus
}
#endif
