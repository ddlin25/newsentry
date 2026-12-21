/**
 * @file chassis_control.c
 * @brief 底盘底层速度控制驱动实现（极简解耦结构，供后续上层自主重构）
 *
 *前缀是g的是全局变量，s是静态变量，局部变量不加前缀。
 *
 * 仅提供：CAN2 四轮注册、逆运动学 + 等比限幅、四轮增量式速度环、安全刹停、云台跟随预留与 DR16 联调入口；
 * 不含旧业务模式，不刷周期 RTT 波形，仅保留状态/故障日志与 g_chassis_dbg 观测结构体。
 */
#include "chassis_control.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "bsp_log.h"
#include "can_device.h"
#include "chassis_dynamics.h"
#include "comp_utils.h"
#include "dr16.h"
#include "dr16_task.h"
#include "gimbal_control.h"

/* ==================== 集中硬件与调参配置 ==================== */

/* 0：首轮上电安全锁（只解算与观测，发 0 电流）；1：正常下发电流 */
#ifndef CHASSIS_ACTUATION_ENABLED
#define CHASSIS_ACTUATION_ENABLED (0U)
#endif

/* 摇杆方向符号与死区（对齐原 sentry 实车标定；底盘系：+X 前、+Y 左、+wz 顺时针） */
#define CHASSIS_STICK_VX_SIGN (-1.0f)
#define CHASSIS_STICK_VY_SIGN (-1.0f)
#define CHASSIS_STICK_WZ_SIGN (1.0f)
#define CHASSIS_STICK_DEADBAND (0.08f)

/* 速度上限（对齐原 sentry：正常平移/旋转满杆 3000，四轮等比限幅上限 5000 RPM） */
#define CHASSIS_MAX_LINEAR_SPEED (3000.0f) /* 平移满杆速度当量 */
#define CHASSIS_MAX_ANGULAR_RATE (3000.0f) /* 旋转满杆速度当量 */
#define CHASSIS_MAX_WHEEL_RPM (5000.0f)    /* 四轮等比限幅上限（防单轮饱和跑偏） */

/* 小陀螺模式参数（参考原 sentry：2 ms 周期斜坡起步，固定 +wz 顺时针旋转） */
#define CHASSIS_SMALL_GYRO_WZ (3000.0f)       /* 小陀螺自转速度当量 */
#define CHASSIS_SMALL_GYRO_MOVE_MAX (3500.0f) /* 小陀螺平移满杆速度当量 */
#define CHASSIS_ACCEL_STEP (24.0f)            /* 2 ms 周期：0->3000 约 0.25 s 柔和起步 */
#define CHASSIS_DECEL_STEP (50.0f)            /* 2 ms 周期：3000->0 约 0.12 s 快速刹停 */

/* 预留云台跟随参数（对标 new_world） */
#define CHASSIS_FOLLOW_GAIN (1.0f)      /* 云台跟随比例系数 */
#define CHASSIS_FOLLOW_DEADBAND (0.02f) /* 归一化偏航误差死区 */

/* 四轮速度环增量式 PID 参数（采用 new_world 实测参数 + 本工程修复版 pid_incremental） */
#define CHASSIS_PID_MAX_OUT (12000.0f)

static const pid_inc_cfg_t s_chassis_pid_cfg[CHASSIS_MOTOR_COUNT] = {
    [CHASSIS_MOTOR_FL] = {.kp = 12.0f,
                          .ki = 50.0f,
                          .kd = 0.0f,
                          .max_out = CHASSIS_PID_MAX_OUT,
                          .deadband = 0.0f,
                          .improve = PID_INC_IMPROVE_NONE},
    [CHASSIS_MOTOR_FR] = {.kp = 12.0f,
                          .ki = 50.0f,
                          .kd = 0.0f,
                          .max_out = CHASSIS_PID_MAX_OUT,
                          .deadband = 0.0f,
                          .improve = PID_INC_IMPROVE_NONE},
    [CHASSIS_MOTOR_RL] = {.kp = 12.0f,
                          .ki = 50.0f,
                          .kd = 0.0f,
                          .max_out = CHASSIS_PID_MAX_OUT,
                          .deadband = 0.0f,
                          .improve = PID_INC_IMPROVE_NONE},
    [CHASSIS_MOTOR_RR] = {.kp = 12.0f,
                          .ki = 50.0f,
                          .kd = 0.0f,
                          .max_out = CHASSIS_PID_MAX_OUT,
                          .deadband = 0.0f,
                          .improve = PID_INC_IMPROVE_NONE},
};

/* 质心偏置配置（参考 new_world 参数；若换车架请按实测 Lx/Ly/dx 调整） */
static const chassis_dynamics_config_t s_chassis_dyn_cfg = {
    .half_wheelbase_m = 0.21f,
    .half_track_m = 0.0f,
    .dx_m = 0.0f,
    .dy_m = 0.0f,
    .com_gain = 0.2f,
    .k_trim = {1.0f, 1.0f, 1.0f, 1.0f},
};

/* ==================== 运行时控制块 ==================== */

volatile chassis_dbg_t g_chassis_dbg = {0};

static dj_motor_bus_t *s_chassis_bus = NULL;
static dj_motor_t s_chassis_motors[CHASSIS_MOTOR_COUNT];
static pid_inc_t s_pid_speed[CHASSIS_MOTOR_COUNT];
static chassis_control_state_t s_chassis_state = {0};

static float s_motor_target_speed[CHASSIS_MOTOR_COUNT];
static float s_torque_ff_current[CHASSIS_MOTOR_COUNT];
static float s_gyro_vx_ramp = 0.0f;
static float s_gyro_vy_ramp = 0.0f;
static float s_gyro_wz_ramp = 0.0f;
static volatile float s_gimbal_yaw_norm = 0.0f;
static volatile bool s_follow_gimbal = false;
static bool s_hw_inited = false;
static bool s_pid_inited = false;
static err_t s_last_tx_err = OK;

static const uint8_t s_chassis_motor_ids[CHASSIS_MOTOR_COUNT] = {
    [CHASSIS_MOTOR_FL] = CHASSIS_MOTOR_FL_ID, /* 4 */
    [CHASSIS_MOTOR_FR] = CHASSIS_MOTOR_FR_ID, /* 3 */
    [CHASSIS_MOTOR_RL] = CHASSIS_MOTOR_RL_ID, /* 2 */
    [CHASSIS_MOTOR_RR] = CHASSIS_MOTOR_RR_ID, /* 1 */
};

static const bool s_chassis_motor_reversed[CHASSIS_MOTOR_COUNT] = {
    [CHASSIS_MOTOR_FL] = CHASSIS_MOTOR_FL_REVERSED,
    [CHASSIS_MOTOR_FR] = CHASSIS_MOTOR_FR_REVERSED,
    [CHASSIS_MOTOR_RL] = CHASSIS_MOTOR_RL_REVERSED,
    [CHASSIS_MOTOR_RR] = CHASSIS_MOTOR_RR_REVERSED,
};

/* ==================== 内部辅助工具 ==================== */

static float chassis_stick_map(float raw) {
  if (!isfinite(raw)) {
    return 0.0f;
  }
  const float db = CHASSIS_STICK_DEADBAND;
  const float shifted =
      (raw > db) ? (raw - db) : ((raw < -db) ? (raw + db) : 0.0f);
  float v = shifted / (1.0f - db);
  clampf(&v, -1.0f, 1.0f);
  return v;
}

/* 左摇杆单位圆限幅：防止斜推满杆比直推快 sqrt(2) 倍 */
static void chassis_clamp_stick_vector(float *x, float *y) {
  if ((x == NULL) || (y == NULL)) {
    return;
  }
  const float mag_sq = (*x) * (*x) + (*y) * (*y);
  if (mag_sq > 1.0f) {
    const float scale = inv_sqrtf(mag_sq);
    *x *= scale;
    *y *= scale;
  }
}

/* 四轮目标转速等比限幅：平移+旋转叠加时防单轮饱和跑偏 */
static void chassis_scale_wheel_speed(float wheel_speed[CHASSIS_MOTOR_COUNT],
                                      float max_rpm) {
  if (max_rpm <= 0.0f) {
    return;
  }
  float max_abs = 0.0f;
  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    const float v_abs = fabsf(wheel_speed[i]);
    if (v_abs > max_abs) {
      max_abs = v_abs;
    }
  }
  if (max_abs > max_rpm) {
    const float scale = max_rpm / max_abs;
    for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
      wheel_speed[i] *= scale;
    }
  }
}

static void chassis_log_tx_error(const char *op, uint8_t motor_idx, err_t err) {
  if ((err == OK) || (err == s_last_tx_err)) {
    return;
  }
  s_last_tx_err = err;
  LOG_WARN("底盘驱动", "CAN2 %s失败 idx=%u id=%u err=%d",
           (op != NULL) ? op : "发送", (unsigned)motor_idx,
           (motor_idx < CHASSIS_MOTOR_COUNT)
               ? (unsigned)s_chassis_motor_ids[motor_idx]
               : 0U,
           (int)err);
}

static void chassis_clear_tx_error(void) {
  if (s_last_tx_err != OK) {
    s_last_tx_err = OK;
    LOG_INFO("底盘驱动", "CAN2 发送恢复正常");
  }
}

static float chassis_ramp_step(float cur, float target) {
  if (!isfinite(target)) {
    return 0.0f;
  }
  const bool accelerating =
      (fabsf(target) > fabsf(cur)) && ((cur * target) >= 0.0f);
  const float step = accelerating ? CHASSIS_ACCEL_STEP : CHASSIS_DECEL_STEP;
  const float diff = target - cur;
  if (diff > step) {
    return cur + step;
  }
  if (diff < -step) {
    return cur - step;
  }
  return target;
}

static void chassis_reset_gyro_ramp(void) {
  s_gyro_vx_ramp = 0.0f;
  s_gyro_vy_ramp = 0.0f;
  s_gyro_wz_ramp = 0.0f;
}

/** 将枪口系期望平移速度 (vx_gun, vy_gun) 按相对偏角 rel_yaw_rad（CCW 为正）旋转到底盘系。 */
static void chassis_transform_gun_to_chassis(float vx_gun, float vy_gun,
                                             float rel_yaw_rad, float *vx_out,
                                             float *vy_out) {
  const float c = cosf(rel_yaw_rad);
  const float s = sinf(rel_yaw_rad);
  *vx_out = vx_gun * c - vy_gun * s;
  *vy_out = vx_gun * s + vy_gun * c;
}

static void chassis_small_gyro_control(const cmd_rc_t *rc) {
  float stick_x = chassis_stick_map(rc->ch.l.y);
  float stick_y = chassis_stick_map(rc->ch.l.x);
  chassis_clamp_stick_vector(&stick_x, &stick_y);

  /* 左摇杆平移（枪口系），右摇杆不参与小陀螺转速/方向控制 */
  const float vx_gun_raw =
      CHASSIS_STICK_VX_SIGN * stick_x * CHASSIS_SMALL_GYRO_MOVE_MAX;
  const float vy_gun_raw =
      CHASSIS_STICK_VY_SIGN * stick_y * CHASSIS_SMALL_GYRO_MOVE_MAX;

  s_gyro_vx_ramp = chassis_ramp_step(s_gyro_vx_ramp, vx_gun_raw);
  s_gyro_vy_ramp = chassis_ramp_step(s_gyro_vy_ramp, vy_gun_raw);
  s_gyro_wz_ramp = chassis_ramp_step(s_gyro_wz_ramp, CHASSIS_SMALL_GYRO_WZ);

  float vx = s_gyro_vx_ramp;
  float vy = s_gyro_vy_ramp;
  float rel_yaw_rad = 0.0f;
  if (gimbal_get_chassis_rel_yaw_rad(&rel_yaw_rad)) {
    chassis_transform_gun_to_chassis(s_gyro_vx_ramp, s_gyro_vy_ramp,
                                     rel_yaw_rad, &vx, &vy);
  }

  chassis_hw_apply_velocity(vx, vy, s_gyro_wz_ramp, "小陀螺速度控制");
}

static float chassis_calc_wz_norm(const cmd_rc_t *rc) {
  if (!s_follow_gimbal) {
    return CHASSIS_STICK_WZ_SIGN * chassis_stick_map(rc->ch.r.x);
  }

  float err = s_gimbal_yaw_norm;
  if (!isfinite(err) || (fabsf(err) < CHASSIS_FOLLOW_DEADBAND)) {
    return 0.0f;
  }
  float out = err * CHASSIS_FOLLOW_GAIN;
  clampf(&out, -1.0f, 1.0f);
  return out;
}

static err_t chassis_apply_wheel_speed(uint8_t index, float target_rpm,
                                       const char *operation) {
  if (index >= CHASSIS_MOTOR_COUNT) {
    return OUT_OF_RANGE;
  }

  dj_motor_feedback_t fb;
  const err_t fb_res = dj_motor_get_feedback(&s_chassis_motors[index], &fb);
  if ((fb_res != OK) || !fb.valid) {
    pid_inc_reset(&s_pid_speed[index]);
    g_chassis_dbg.target[index] = target_rpm;
    g_chassis_dbg.speed[index] = 0;
    g_chassis_dbg.cmd[index] = 0;
    const err_t tx_res = dj_motor_set_command(&s_chassis_motors[index], 0);
    if (tx_res != OK) {
      chassis_log_tx_error(operation, index, tx_res);
    }
    return tx_res;
  }

  float cmd_f = pid_inc_calc(&s_pid_speed[index], target_rpm,
                             (float)fb.speed_rpm) +
                s_torque_ff_current[index];
  const float limit = (float)dj_motor_drv_command_limit(DJ_MOTOR_M3508);
  if (!isfinite(cmd_f)) {
    cmd_f = 0.0f;
  } else {
    clampf(&cmd_f, -limit, limit);
  }

  const int16_t out_cmd =
      (CHASSIS_ACTUATION_ENABLED != 0U) ? (int16_t)cmd_f : 0;
  g_chassis_dbg.target[index] = target_rpm;
  g_chassis_dbg.speed[index] = fb.speed_rpm;
  g_chassis_dbg.cmd[index] = out_cmd;

  const err_t tx_res = dj_motor_set_command(&s_chassis_motors[index], out_cmd);
  if (tx_res != OK) {
    chassis_log_tx_error(operation, index, tx_res);
  }
  return tx_res;
}

/* ==================== 对外接口 ==================== */

err_t chassis_control_init(void) {
  memset(&s_chassis_state, 0, sizeof(s_chassis_state));
  memset((void *)&g_chassis_dbg, 0, sizeof(g_chassis_dbg));
  s_hw_inited = false;
  s_last_tx_err = OK;

  const err_t bus_res = can_device_acquire_dj_bus2(&s_chassis_bus);
  if (bus_res != OK) {
    LOG_ERROR("底盘驱动", "CAN2 大疆电机总线按需注册失败 err=%d",
              (int)bus_res);
    return bus_res;
  }

  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    const err_t res = dj_motor_init(&s_chassis_motors[i], s_chassis_bus,
                                    DJ_MOTOR_M3508, s_chassis_motor_ids[i],
                                    s_chassis_motor_reversed[i]);
    if (res != OK) {
      LOG_ERROR("底盘驱动", "CAN2 M3508 注册失败 idx=%u id=%u err=%d",
                (unsigned)i, (unsigned)s_chassis_motor_ids[i], (int)res);
      return res;
    }
  }

  s_hw_inited = true;
  LOG_DEBUG("底盘驱动", "CAN2 底盘 4xM3508 注册完成 (FL=4 FR=3 RL=2 RR=1)");
  return OK;
}

void chassis_speed_pid_init(void) {
  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    const err_t res = pid_inc_init(&s_pid_speed[i], &s_chassis_pid_cfg[i]);
    if (res != OK) {
      LOG_ERROR("底盘驱动", "速度环增量式 PID 初始化失败 idx=%u err=%d",
                (unsigned)i, (int)res);
    }
  }

  chassis_dynamics_set_config(&s_chassis_dyn_cfg);
  s_pid_inited = true;
  LOG_INFO("底盘驱动", "底盘增量式速度环 PID 与动力学初始化完成 (actuation=%u)",
           (unsigned)CHASSIS_ACTUATION_ENABLED);
}

dj_motor_t *chassis_get_motor(chassis_motor_index_e index) {
  if ((uint32_t)index >= (uint32_t)CHASSIS_MOTOR_COUNT) {
    return NULL;
  }
  return s_chassis_motors[index].initialized ? &s_chassis_motors[index] : NULL;
}

pid_inc_t *chassis_get_speed_pid(chassis_motor_index_e index) {
  if ((uint32_t)index >= (uint32_t)CHASSIS_MOTOR_COUNT) {
    return NULL;
  }
  return &s_pid_speed[index];
}

void chassis_set_gimbal_yaw_norm(float yaw_norm) {
  if (!isfinite(yaw_norm)) {
    s_gimbal_yaw_norm = 0.0f;
    return;
  }
  clampf(&yaw_norm, -1.0f, 1.0f);
  s_gimbal_yaw_norm = yaw_norm;
}

void chassis_set_follow_mode(bool enable) { s_follow_gimbal = enable; }

void chassis_hw_apply_velocity(float vx_cmd, float vy_cmd, float wz_cmd,
                               const char *operation) {
  if (!s_hw_inited) {
    return;
  }
  if (!s_pid_inited) {
    chassis_speed_pid_init();
  }
  if (!isfinite(vx_cmd) || !isfinite(vy_cmd) || !isfinite(wz_cmd)) {
    chassis_hw_stop();
    return;
  }

  s_chassis_state.command.vx = vx_cmd;
  s_chassis_state.command.vy = vy_cmd;
  s_chassis_state.command.wz = wz_cmd;
  s_chassis_state.enabled = 1U;

  g_chassis_dbg.vx = vx_cmd;
  g_chassis_dbg.vy = vy_cmd;
  g_chassis_dbg.wz = wz_cmd;
  g_chassis_dbg.enabled = 1U;

  chassis_dynamics_feedforward(s_torque_ff_current);
  chassis_dynamics_inverse(vx_cmd, vy_cmd, wz_cmd, s_motor_target_speed);
  chassis_scale_wheel_speed(s_motor_target_speed, CHASSIS_MAX_WHEEL_RPM);

  bool any_err = false;
  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    if (chassis_apply_wheel_speed(i, s_motor_target_speed[i], operation) !=
        OK) {
      any_err = true;
    }
  }
  if (!any_err) {
    chassis_clear_tx_error();
  }
}

void chassis_hw_stop(void) {
  chassis_reset_gyro_ramp();
  s_chassis_state.command.vx = 0.0f;
  s_chassis_state.command.vy = 0.0f;
  s_chassis_state.command.wz = 0.0f;
  s_chassis_state.enabled = 0U;

  if (s_pid_inited) {
    for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
      pid_inc_reset(&s_pid_speed[i]);
    }
  }

  g_chassis_dbg.vx = 0.0f;
  g_chassis_dbg.vy = 0.0f;
  g_chassis_dbg.wz = 0.0f;
  g_chassis_dbg.enabled = 0U;
  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    s_motor_target_speed[i] = 0.0f;
    g_chassis_dbg.target[i] = 0.0f;
    g_chassis_dbg.cmd[i] = 0;
  }

  if ((s_chassis_bus != NULL) && s_chassis_bus->initialized) {
    const err_t res =
        dj_motor_zero_and_flush(s_chassis_bus, DJ_MOTOR_GROUP_200);
    if (res != OK) {
      chassis_log_tx_error("停机零电流", CHASSIS_MOTOR_COUNT, res);
    } else {
      chassis_clear_tx_error();
    }
  }
}

void Chassis_Mode(void) {
  static uint8_t s_last_state = 0xFFU;

  if (!s_hw_inited) {
    return;
  }
  if (!s_pid_inited) {
    chassis_speed_pid_init();
  }

  cmd_rc_t rc;
  const bool rc_online = DR16_GetSnapshot(dr16, &rc);
  uint8_t cur_state = 3U;
  if (!rc_online) {
    cur_state = 0U;
  } else if (rc.sw_l == CMD_SW_MID) {
    cur_state = 1U;
  } else if (rc.sw_l == CMD_SW_DOWN) {
    cur_state = 2U;
  }

  if (cur_state != s_last_state) {
    if (cur_state == 0U) {
      LOG_WARN("底盘驱动", "DR16 离线，底盘停机");
    } else if (cur_state == 1U) {
      chassis_reset_gyro_ramp();
      LOG_INFO("底盘驱动", "底盘使能（MID 档直控）");
    } else if (cur_state == 2U) {
      chassis_reset_gyro_ramp();
      LOG_INFO("底盘驱动", "底盘使能（DOWN 档小陀螺）");
    } else {
      LOG_INFO("底盘驱动", "底盘停机（sw_l=%u）", (unsigned)rc.sw_l);
    }
    s_last_state = cur_state;
  }

  if (cur_state == 2U) {
    chassis_small_gyro_control(&rc);
    return;
  }
  if (cur_state != 1U) {
    chassis_hw_stop();
    return;
  }

  float stick_x = chassis_stick_map(rc.ch.l.y);
  float stick_y = chassis_stick_map(rc.ch.l.x);
  chassis_clamp_stick_vector(&stick_x, &stick_y);

  const float vx = CHASSIS_STICK_VX_SIGN * stick_x * CHASSIS_MAX_LINEAR_SPEED;
  const float vy = CHASSIS_STICK_VY_SIGN * stick_y * CHASSIS_MAX_LINEAR_SPEED;
  const float wz = chassis_calc_wz_norm(&rc) * CHASSIS_MAX_ANGULAR_RATE;

  chassis_hw_apply_velocity(vx, vy, wz, "底盘速度控制");
}
