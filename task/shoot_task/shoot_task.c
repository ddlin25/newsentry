/**
 * @file shoot_task.c
 * @brief 发射控制任务底层骨架（2 ms 奇数 tick 周期，供后续接入上层控制算法）
 */
#include "shoot_task.h"

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

volatile err_t shoot_status = PENDING;

void shoot_task(void *argument) {
  RM_UNUSED(argument);

  LOG_INFO("发射任务", "底层骨架任务已启动（2ms 奇数 tick，待接入上层控制）");
  shoot_status = OK;

  /* 对齐奇数 tick（2 ms 周期），与共享 CAN1 的云台任务错开 1 ms 减少总线突发。 */
  TickType_t last_wake_tick = xTaskGetTickCount();
  if ((last_wake_tick & 1U) == 0U) {
    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(1U));
  }

  for (;;) {
    /* TODO: 接入摩擦轮与拨弹盘控制逻辑。 */
    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(2U));
  }
}
