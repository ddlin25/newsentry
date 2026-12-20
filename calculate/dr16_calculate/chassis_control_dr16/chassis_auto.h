/**
 * @file chassis_auto.h
 * @brief 底盘自动导航控制接口（视觉 SN/SX 导航帧接管骨架）
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 全局波形观测结构体（供 Ozone / J-Scope 直接观测） */
typedef struct {
  float nav_vx_mps;
  float nav_wz_rad_s;
  float cmd_vx;
  float cmd_vy;
  float cmd_wz;
  uint8_t vision_online;
  uint8_t vision_mode;
  uint8_t nav_active;
} chassis_auto_debug_t;

extern volatile chassis_auto_debug_t chassis_auto_dbg;

void chassis_auto_init(void);
void chassis_auto_reset(void);

/**
 * @brief 执行一拍自动导航控制（2 ms 周期：消费视觉 SN/SX 快照，离线自动刹停）
 */
void chassis_auto_step(void);

#ifdef __cplusplus
}
#endif
