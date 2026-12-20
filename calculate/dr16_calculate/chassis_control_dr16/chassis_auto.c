/**
 * @file chassis_auto.c
 * @brief 底盘自动导航控制实现（骨架，待接入 vision_task 导航快照与物理换算）
 */
#include "chassis_auto.h"

#include "chassis_control.h"

volatile chassis_auto_debug_t chassis_auto_dbg = {0};

void chassis_auto_init(void) { chassis_auto_reset(); }

void chassis_auto_reset(void) {
  chassis_auto_dbg.nav_vx_mps = 0.0f;
  chassis_auto_dbg.nav_wz_rad_s = 0.0f;
  chassis_auto_dbg.cmd_vx = 0.0f;
  chassis_auto_dbg.cmd_vy = 0.0f;
  chassis_auto_dbg.cmd_wz = 0.0f;
  chassis_auto_dbg.vision_online = 0U;
  chassis_auto_dbg.vision_mode = 0U;
  chassis_auto_dbg.nav_active = 0U;
}

void chassis_auto_step(void) {
  /* TODO: 读取视觉导航帧快照并调用 chassis_hw_apply_velocity()，离线时调用 chassis_hw_stop()。 */
  chassis_hw_stop();
}
