#include "imu_onboard_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "spi.h"
#include "task.h"
#include "tim.h"

IMUOnboard_t *imu_onboard = NULL;

IMUOnboard_t *imu_onboard_task_get(void) { return imu_onboard; }

void imu_onboard_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("板载IMU任务", "开始初始化 RM C 板板载 BMI088 (SPI1 + TIM10_CH1)");
  static IMUOnboard_t instance;

  err_t status = imu_onboard_init(&instance, &hspi1, &htim10, TIM_CHANNEL_1);
  if (status != OK) {
    LOG_ERROR("板载IMU任务", "BMI088 初始化失败，错误码=%d", (int)status);
    imu_onboard_emergency_heater_off();
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  imu_onboard = &instance;
  LOG_INFO("板载IMU任务", "BMI088 已就绪，进入 1kHz 姿态解算与恒温控制循环");

  bool logged_init_cal = false;
  bool logged_thermal_cal = false;

  TickType_t last_wake_tick = xTaskGetTickCount();
  for (;;) {
    (void)imu_onboard_update(imu_onboard);

    if (!logged_init_cal && imu_onboard->calibrated_) {
      logged_init_cal = true;
      LOG_INFO("板载IMU任务", "开机初始零偏校准完成，等待恒温稳定后精校");
    }
    if (!logged_thermal_cal && imu_onboard->thermal_calibrated_) {
      logged_thermal_cal = true;
      LOG_INFO("板载IMU任务", "恒温稳定零偏精校完成");
    }

    vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(1U));
  }
}
