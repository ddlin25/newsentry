/**
 * @file shoot_control.c
 * @brief 发射机构控制解算实现（VT13 遥控器；已按实车对应 CAN1 2xM3508 + 1xM2006 ID）
 */
#include "shoot_control.h"

#include "bsp_log.h"
#include "can_device.h"

static dj_motor_bus_t *shoot_bus_ = NULL;
static dj_motor_t shoot_motors_[SHOOT_MOTOR_COUNT];

err_t shoot_control_init(void) {
  err_t res = can_device_acquire_dj_bus1(&shoot_bus_);
  if (res != OK) {
    LOG_ERROR("发射计算", "VT13 CAN1 大疆电机总线按需注册失败 err=%d",
              (int)res);
    return res;
  }

  res = dj_motor_init(&shoot_motors_[SHOOT_MOTOR_FRIC_R], shoot_bus_,
                            DJ_MOTOR_M3508, SHOOT_MOTOR_FRIC_R_ID,
                            SHOOT_MOTOR_FRIC_R_REVERSED);
  if (res != OK) {
    LOG_ERROR("发射计算", "VT13 CAN1 右摩擦轮 M3508(ID=%u) 注册失败 err=%d",
              (unsigned)SHOOT_MOTOR_FRIC_R_ID, (int)res);
    return res;
  }

  res = dj_motor_init(&shoot_motors_[SHOOT_MOTOR_FRIC_L], shoot_bus_,
                      DJ_MOTOR_M3508, SHOOT_MOTOR_FRIC_L_ID,
                      SHOOT_MOTOR_FRIC_L_REVERSED);
  if (res != OK) {
    LOG_ERROR("发射计算", "VT13 CAN1 左摩擦轮 M3508(ID=%u) 注册失败 err=%d",
              (unsigned)SHOOT_MOTOR_FRIC_L_ID, (int)res);
    return res;
  }

  res = dj_motor_init(&shoot_motors_[SHOOT_MOTOR_TRIGGER], shoot_bus_,
                      DJ_MOTOR_M2006, SHOOT_MOTOR_TRIGGER_ID,
                      SHOOT_MOTOR_TRIGGER_REVERSED);
  if (res != OK) {
    LOG_ERROR("发射计算", "VT13 CAN1 拨弹盘 M2006(ID=%u) 注册失败 err=%d",
              (unsigned)SHOOT_MOTOR_TRIGGER_ID, (int)res);
    return res;
  }

  LOG_DEBUG("发射计算", "VT13 CAN1 发射电机注册完成 (FRIC_R=1[rev] FRIC_L=2 TRIG=3)");
  return OK;
}

dj_motor_t *shoot_get_motor(shoot_motor_index_e index) {
  if ((uint32_t)index >= (uint32_t)SHOOT_MOTOR_COUNT) {
    return NULL;
  }
  return shoot_motors_[index].initialized ? &shoot_motors_[index] : NULL;
}

void shoot_hw_stop(void) {
  if ((shoot_bus_ != NULL) && shoot_bus_->initialized) {
    (void)dj_motor_zero_and_flush(shoot_bus_, DJ_MOTOR_GROUP_200);
  }
}

void Shoot_Mode(void) {
  /* TODO: 读取 vt13_task_get() 状态，执行摩擦轮与拨弹控制。 */
  shoot_hw_stop();
}
