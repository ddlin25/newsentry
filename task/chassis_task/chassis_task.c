/**
 * @file chassis_task.c
 * @brief 底盘控制任务底层骨架（2 ms 周期，供后续接入上层控制算法）
 */
#include "chassis_task.h"

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

volatile err_t chassis_status = PENDING;

void chassis_task(void *argument) {
  RM_UNUSED(argument);

  LOG_INFO("底盘任务", "底层骨架任务已启动（2ms 周期，待接入上层控制）");
  chassis_status = OK;

  TickType_t last_wake_tick = xTaskGetTickCount();
  for (;;) {
    /* TODO: 接入底盘运动学/PID 控制与电机发送逻辑。 */
    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(2U));
  }
}
