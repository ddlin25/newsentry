/**
 * @file chassis_task.c
 * @brief 底盘控制任务（2 ms 绝对周期，调用 chassis_speed_pid_init 与 Chassis_Mode）
 */
#include "chassis_task.h"

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "chassis_control.h"
#include "comp_utils.h"
#include "motor_id_config.h"
#include "task.h"

volatile err_t chassis_status = PENDING;

void chassis_task(void *argument) {
  RM_UNUSED(argument);

#if (CAN_DEV_ENABLE_CHASSIS != 0U)
  chassis_speed_pid_init();
  LOG_INFO("底盘任务", "底盘控制任务已启动（2ms 周期）");
#else
  LOG_INFO("底盘任务", "底盘设备已按需禁用（CAN_DEV_ENABLE_CHASSIS=0）");
#endif
  chassis_status = OK;

  TickType_t last_wake_tick = xTaskGetTickCount();
  for (;;) {
#if (CAN_DEV_ENABLE_CHASSIS != 0U)
    Chassis_Mode();
#endif
    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(2U));
  }
}
