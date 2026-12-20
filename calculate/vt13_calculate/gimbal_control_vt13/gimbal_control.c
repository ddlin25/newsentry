/**
 * @file gimbal_control.c
 * @brief 云台控制解算实现（VT13 遥控器；已按实车对应 CAN1/CAN2 三轴电机 ID）
 */
#include "gimbal_control.h"

#include "bsp_log.h"
#include "can_device.h"
#include "comp_utils.h"

static dj_motor_bus_t *gimbal_bus_ = NULL;
static dj_motor_t gimbal_sy_motor_;
static STM32CAN_t *gimbal_pitch_can_ = NULL;
static motor_t *gimbal_pitch_motor_ = NULL;
static STM32CAN_t *gimbal_by_can_ = NULL;
static motor_t *gimbal_by_motor_ = NULL;

err_t gimbal_control_init(void) {
  err_t res = OK;
  RM_UNUSED(res);

#if (CAN_DEV_ENABLE_GIMBAL_SY != 0U)
  /* 1. 小 Yaw：按需获取 CAN1 大疆总线并注册 GM6020（ID=1，独占 0x1FF，反馈 0x205） */
  res = can_device_acquire_dj_bus1(&gimbal_bus_);
  if (res != OK) {
    LOG_ERROR("云台计算", "VT13 CAN1 大疆总线按需注册失败 err=%d", (int)res);
    return res;
  }
  res = dj_motor_init(&gimbal_sy_motor_, gimbal_bus_, DJ_MOTOR_GM6020,
                      GIMBAL_SY_MOTOR_ID, GIMBAL_SY_MOTOR_REVERSED);
  if (res != OK) {
    LOG_ERROR("云台计算", "VT13 CAN1 小 Yaw GM6020(ID=%u) 注册失败 err=%d",
              (unsigned)GIMBAL_SY_MOTOR_ID, (int)res);
    return res;
  }
#endif

#if (CAN_DEV_ENABLE_GIMBAL_PITCH != 0U)
  /* 2. Pitch：在 CAN1 按需注册 DM4310 */
  STM32CAN_t *can1 = can_device_get_can1();
  static const dm_motor_config_t pitch_cfg = {
      .index = GIMBAL_PITCH_DM_INDEX,
      .id = GIMBAL_PITCH_DM_CAN_ID,
      .mst_id = GIMBAL_PITCH_DM_MST_ID,
      .mode = mit_mode,
      .pmax = GIMBAL_PITCH_DM_PMAX,
      .vmax = GIMBAL_PITCH_DM_VMAX,
      .tmax = GIMBAL_PITCH_DM_TMAX,
  };
  res = dm_motor_register(can1, &pitch_cfg, &gimbal_pitch_motor_);
  if (res != OK) {
    LOG_ERROR("云台计算", "VT13 CAN1 Pitch DM4310(0x%X/0x%X) 注册失败 err=%d",
              (unsigned)GIMBAL_PITCH_DM_CAN_ID,
              (unsigned)GIMBAL_PITCH_DM_MST_ID, (int)res);
    return res;
  }
  gimbal_pitch_can_ = can1;
#endif

#if (CAN_DEV_ENABLE_GIMBAL_BIG_YAW != 0U)
  /* 3. 大 Yaw：在 CAN2 按需注册 DM4310 */
  STM32CAN_t *can2 = can_device_get_can2();
  static const dm_motor_config_t by_cfg = {
      .index = GIMBAL_BY_DM_INDEX,
      .id = GIMBAL_BY_DM_CAN_ID,
      .mst_id = GIMBAL_BY_DM_MST_ID,
      .mode = mit_mode,
      .pmax = GIMBAL_BY_DM_PMAX,
      .vmax = GIMBAL_BY_DM_VMAX,
      .tmax = GIMBAL_BY_DM_TMAX,
  };
  res = dm_motor_register(can2, &by_cfg, &gimbal_by_motor_);
  if (res != OK) {
    LOG_ERROR("云台计算", "VT13 CAN2 大 Yaw DM4310(0x%X/0x%X) 注册失败 err=%d",
              (unsigned)GIMBAL_BY_DM_CAN_ID, (unsigned)GIMBAL_BY_DM_MST_ID,
              (int)res);
    return res;
  }
  gimbal_by_can_ = can2;
#endif

  LOG_DEBUG("云台计算", "VT13 云台电机按需注册完成 (SY=%u Pitch=%u BY=%u)",
            (unsigned)CAN_DEV_ENABLE_GIMBAL_SY,
            (unsigned)CAN_DEV_ENABLE_GIMBAL_PITCH,
            (unsigned)CAN_DEV_ENABLE_GIMBAL_BIG_YAW);
  return OK;
}

dj_motor_t *gimbal_get_sy_motor(void) {
  return gimbal_sy_motor_.initialized ? &gimbal_sy_motor_ : NULL;
}
motor_t *gimbal_get_pitch_motor(void) { return gimbal_pitch_motor_; }
motor_t *gimbal_get_big_yaw_motor(void) { return gimbal_by_motor_; }

void gimbal_hw_stop(void) {
  if ((gimbal_bus_ != NULL) && gimbal_bus_->initialized &&
      gimbal_sy_motor_.initialized) {
    (void)dj_motor_zero_and_flush(gimbal_bus_, DJ_MOTOR_GROUP_1FF);
  }
  if ((gimbal_pitch_can_ != NULL) && (gimbal_pitch_motor_ != NULL)) {
    dm_motor_disable(gimbal_pitch_can_, gimbal_pitch_motor_);
  }
  if ((gimbal_by_can_ != NULL) && (gimbal_by_motor_ != NULL)) {
    dm_motor_disable(gimbal_by_can_, gimbal_by_motor_);
  }
}

void Gimbal_Mode(void) {
  /* TODO: 读取 vt13_task_get() 与双 IMU（板载 BMI088 + CAN2 DM-IMU）执行云台控制。 */
  gimbal_hw_stop();
}
