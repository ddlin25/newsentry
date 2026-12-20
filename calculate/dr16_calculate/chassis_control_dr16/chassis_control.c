/**
 * @file chassis_control.c
 * @brief 底盘控制解算实现（DR16 遥控器；已按实车对应 CAN2 4 台 M3508 ID）
 */
#include "chassis_control.h"

#include "bsp_log.h"
#include "can_device.h"
#include "chassis_auto.h"
#include "comp_utils.h"

static dj_motor_bus_t *chassis_bus_ = NULL;
static dj_motor_t chassis_motors_[CHASSIS_MOTOR_COUNT];
static chassis_control_state_t chassis_state_ = {0};

static const uint8_t chassis_motor_ids_[CHASSIS_MOTOR_COUNT] = {
    [CHASSIS_MOTOR_FL] = CHASSIS_MOTOR_FL_ID, /* 4 */
    [CHASSIS_MOTOR_FR] = CHASSIS_MOTOR_FR_ID, /* 3 */
    [CHASSIS_MOTOR_RL] = CHASSIS_MOTOR_RL_ID, /* 2 */
    [CHASSIS_MOTOR_RR] = CHASSIS_MOTOR_RR_ID, /* 1 */
};

static const bool chassis_motor_reversed_[CHASSIS_MOTOR_COUNT] = {
    [CHASSIS_MOTOR_FL] = CHASSIS_MOTOR_FL_REVERSED,
    [CHASSIS_MOTOR_FR] = CHASSIS_MOTOR_FR_REVERSED,
    [CHASSIS_MOTOR_RL] = CHASSIS_MOTOR_RL_REVERSED,
    [CHASSIS_MOTOR_RR] = CHASSIS_MOTOR_RR_REVERSED,
};

err_t chassis_control_init(void) {
  chassis_state_.command.vx = 0.0f;
  chassis_state_.command.vy = 0.0f;
  chassis_state_.command.wz = 0.0f;
  chassis_state_.command_limit = 0.0f;
  chassis_state_.enabled = 0U;

  const err_t bus_res = can_device_acquire_dj_bus2(&chassis_bus_);
  if (bus_res != OK) {
    LOG_ERROR("底盘计算", "CAN2 大疆电机总线按需注册失败 err=%d",
              (int)bus_res);
    return bus_res;
  }

  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    const err_t res = dj_motor_init(&chassis_motors_[i], chassis_bus_,
                                    DJ_MOTOR_M3508, chassis_motor_ids_[i],
                                    chassis_motor_reversed_[i]);
    if (res != OK) {
      LOG_ERROR("底盘计算", "CAN2 M3508 注册失败 idx=%u id=%u err=%d",
                (unsigned)i, (unsigned)chassis_motor_ids_[i], (int)res);
      return res;
    }
  }

  chassis_auto_init();
  LOG_DEBUG("底盘计算", "CAN2 底盘 4xM3508 注册完成 (FL=4 FR=3 RL=2 RR=1)");
  return OK;
}

dj_motor_t *chassis_get_motor(chassis_motor_index_e index) {
  if ((uint32_t)index >= (uint32_t)CHASSIS_MOTOR_COUNT) {
    return NULL;
  }
  return chassis_motors_[index].initialized ? &chassis_motors_[index] : NULL;
}

void chassis_hw_apply_velocity(float vx_cmd, float vy_cmd, float wz_cmd,
                               const char *operation) {
  chassis_state_.command.vx = vx_cmd;
  chassis_state_.command.vy = vy_cmd;
  chassis_state_.command.wz = wz_cmd;
  chassis_state_.enabled = 1U;
  RM_UNUSED(operation);

  /* TODO: 接入运动学解算、速度环计算并调用 dj_motor_set_command(&chassis_motors_[i], cmd)。 */
}

void chassis_hw_stop(void) {
  chassis_state_.command.vx = 0.0f;
  chassis_state_.command.vy = 0.0f;
  chassis_state_.command.wz = 0.0f;
  chassis_state_.enabled = 0U;

  if ((chassis_bus_ != NULL) && chassis_bus_->initialized) {
    (void)dj_motor_zero_and_flush(chassis_bus_, DJ_MOTOR_GROUP_200);
  }
}

void Chassis_Mode(void) {
  /* TODO: 读取 dr16_task_get() 状态，按档位切换停机/遥控/小陀螺/自动导航。 */
  chassis_hw_stop();
}
