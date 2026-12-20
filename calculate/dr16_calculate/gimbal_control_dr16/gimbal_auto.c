/**
 * @file gimbal_auto.c
 * @brief 云台视觉决策自动模式实现（骨架，待接入板载 BMI088 / CAN2 IMU 与视觉快照）
 */
#include "gimbal_auto.h"

#include "comp_utils.h"
#include "gimbal_control.h"

volatile gimbal_auto_debug_t gimbal_auto_dbg = {0};

static gimbal_auto_state_e gimbal_auto_state = GIMBAL_AUTO_STATE_IDLE;

void gimbal_auto_init(void) { gimbal_auto_reset(); }

void gimbal_auto_reset(void) {
  gimbal_auto_state = GIMBAL_AUTO_STATE_IDLE;
  gimbal_auto_dbg.yaw_target_deg = 0.0f;
  gimbal_auto_dbg.yaw_actual_deg = 0.0f;
  gimbal_auto_dbg.pitch_target_deg = 0.0f;
  gimbal_auto_dbg.pitch_actual_deg = 0.0f;
  gimbal_auto_dbg.by_target_deg = 0.0f;
  gimbal_auto_dbg.by_actual_deg = 0.0f;
  gimbal_auto_dbg.sy_target_deg = 0.0f;
  gimbal_auto_dbg.sy_enc_deg = 0.0f;
  gimbal_auto_dbg.state = (uint8_t)GIMBAL_AUTO_STATE_IDLE;
  gimbal_auto_dbg.onboard_imu_ok = 0U;
  gimbal_auto_dbg.can_imu_ok = 0U;
  gimbal_auto_dbg.vision_online = 0U;
  gimbal_auto_dbg.vision_mode = 0U;
  gimbal_auto_dbg.want_fire = 0U;
}

void gimbal_auto_step(bool patrol_scan) {
  RM_UNUSED(patrol_scan);

  /* TODO: 读取 imu_onboard_task_get() / imu_can_task_get() / vision 快照并输出 gimbal_hw_apply_cmd()。 */
}

gimbal_auto_state_e gimbal_auto_get_state(void) { return gimbal_auto_state; }

bool gimbal_auto_want_fire(void) { return gimbal_auto_dbg.want_fire != 0U; }
