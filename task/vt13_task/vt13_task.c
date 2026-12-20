#include "vt13_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"
#include "usart.h"

#define VT13_OFFLINE_TIMEOUT_MS (50u)

//! 全局 VT13 遥控器对象指针。
vt13_t *vt13 = NULL;

//! VT13 FreeRTOS 任务：初始化 USART1 接收，周期刷新在线状态与解析结果。
void vt13_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("VT13任务", "任务开始初始化遥控器 (USART1)");
  static vt13_t instance;
  err_t status = vt13_init(&instance, &huart1);
  vt13 = &instance;
  vt13->thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = vt13_start(vt13);
  }
  if (status != OK) {
    LOG_ERROR("VT13任务", "USART1 遥控器启动失败，错误码=%d", (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("VT13任务", "USART1 遥控器已启动，进入数据更新循环");

  for (;;) {
    vt13_update(vt13, VT13_OFFLINE_TIMEOUT_MS);
  }
}
