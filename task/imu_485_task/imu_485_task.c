#include "imu_485_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "imu_rs485.h"
#include "task.h"
#include "usart.h"

IMU485_t *imu_485_device = NULL;

void imu_485_task(void *argument) {
  RM_UNUSED(argument);

  /* 等待上电电源与 DM-IMU-L1 内部传感器完成冷启动，避免过早向 485 总线发包。 */
  vTaskDelay(pdMS_TO_TICKS(300U));

  LOG_DEBUG("IMU485任务", "任务开始初始化 RS485 IMU (USART6)");
  static IMU485_t instance;
  err_t status = imu_485_init(&instance, &huart6);
  imu_485_device = &instance;
  instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = imu_485_start(imu_485_device);
  }
  if (status != OK) {
    LOG_ERROR("IMU485任务", "USART6 RS485 IMU 启动失败，错误码=%d",
              (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("IMU485任务", "USART6 RS485 IMU 已启动，进入自动轮询与接收循环");

  for (;;) {
    imu_485_update(imu_485_device, IMU485_OFFLINE_TIMEOUT_MS);
  }
}
