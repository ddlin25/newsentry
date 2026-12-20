/**
 * @file gimbal_auto.h
 * @brief 云台视觉决策自动模式接口（板载 BMI088 + CAN2 DM-IMU 双 IMU 骨架）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 云台自动模式状态枚举 */
typedef enum {
  GIMBAL_AUTO_STATE_IDLE = 0U,   /* 未就绪/停机 */
  GIMBAL_AUTO_STATE_PATROL = 1U, /* 无目标巡逻 */
  GIMBAL_AUTO_STATE_AIM = 2U,    /* 视觉锁定目标自瞄跟踪 */
} gimbal_auto_state_e;

/** 全局波形观测结构体（供 Ozone / J-Scope 直接观测） */
typedef struct {
  float yaw_target_deg;
  float yaw_actual_deg;
  float pitch_target_deg;
  float pitch_actual_deg;
  float by_target_deg;
  float by_actual_deg;
  float sy_target_deg;
  float sy_enc_deg;
  uint8_t state;
  uint8_t onboard_imu_ok;
  uint8_t can_imu_ok;
  uint8_t vision_online;
  uint8_t vision_mode;
  uint8_t want_fire;
} gimbal_auto_debug_t;

extern volatile gimbal_auto_debug_t gimbal_auto_dbg;

void gimbal_auto_init(void);
void gimbal_auto_reset(void);

/**
 * @brief 执行一拍云台自动模式控制（2 ms 周期）
 */
void gimbal_auto_step(bool patrol_scan);

/** 查询当前自动模式运行状态 */
gimbal_auto_state_e gimbal_auto_get_state(void);

/** 查询视觉是否请求开火 */
bool gimbal_auto_want_fire(void);

#ifdef __cplusplus
}
#endif
