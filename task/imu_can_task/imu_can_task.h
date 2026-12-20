#pragma once

#include "comp_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/* IMU 对象由 can_device 模块注册，任务通过 can_device_get_imu() 访问。 */
void imu_can_task(void *argument);

#ifdef __cplusplus
}
#endif
