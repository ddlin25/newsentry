/**
 * @file chassis_task.h
 * @brief 底盘控制任务头文件（底层框架骨架）
 */
#pragma once

#include "comp_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 底盘任务状态
 */
extern volatile err_t chassis_status;

/**
 * @brief 底盘任务入口函数（2 ms 固定周期骨架）
 * @param argument FreeRTOS 任务参数（未使用）
 */
void chassis_task(void *argument);

#ifdef __cplusplus
}
#endif
