#include "dr16_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"
#include "usart.h"

//! 全局 DR16 对象指针，供其他业务模块只读读取遥控器状态。
DR16_t *dr16 = NULL;

//! DR16 FreeRTOS 任务：初始化 USART3 (DBUS) 接收，周期刷新在线状态与解析结果。
void dr16_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("DR16任务", "任务开始初始化遥控器 (USART3)");
  static DR16_t dr16_instance;
  err_t status = DR16_Init(&dr16_instance, &huart3);
  dr16 = &dr16_instance;
  dr16->thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = DR16_Start(dr16);
  }
  if (status != OK) {
    LOG_ERROR("DR16任务", "USART3 遥控器启动失败，错误码=%d", (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("DR16任务", "USART3 遥控器已启动，进入数据更新循环");

  for (;;) {
    DR16_Update(dr16, DR16_OFFLINE_TIMEOUT_MS);
  }
}
