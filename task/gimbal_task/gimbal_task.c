/**
 * @file gimbal_task.c
 * @brief 云台控制任务底层骨架（2 ms 偶数 tick 周期，供后续接入上层控制算法）
 */
#include "gimbal_task.h"

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

volatile err_t gimbal_status = PENDING;

void gimbal_task(void *argument) {
  RM_UNUSED(argument);

  LOG_INFO("云台任务", "底层骨架任务已启动（2ms 偶数 tick，待接入上层控制）");
  gimbal_status = OK;

  /* 对齐偶数 tick（2 ms 周期），与共享 CAN1 的发射任务错开 1 ms 减少总线突发。 */
  TickType_t last_wake_tick = xTaskGetTickCount();
  if ((last_wake_tick & 1U) != 0U) {
    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(1U));
  }

  for (;;) {
    /* TODO: 接入云台姿态闭环、视觉自瞄与电机控制逻辑。 */
    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(2U));
  }
}
