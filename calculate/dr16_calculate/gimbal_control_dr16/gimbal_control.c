/**
 * @file gimbal_control.c
 * @brief 云台控制解算实现（DR16 遥控器；已按实车对应 CAN1/CAN2 三轴电机 ID）
 */
#include "gimbal_control.h"

#include <math.h>
#include <string.h>

#include "bsp_log.h"
#include "can_device.h"
#include "comp_utils.h"
#include "gimbal_auto.h"

typedef struct {
  STM32CAN_t *can;
  motor_t *motor;
  uint16_t tx_divider;
  bool enabled;
  bool startup_disabled;
  uint16_t tx_div_cnt;
} gimbal_dm_ch_t;

static dj_motor_bus_t *gimbal_bus_ = NULL;
static dj_motor_t gimbal_sy_motor_;
static gimbal_dm_ch_t gimbal_pitch_ch_ = {0};
static gimbal_dm_ch_t gimbal_big_yaw_ch_ = {0};

static float gimbal_clampf(float v, float lo, float hi) {
  if (!isfinite(v)) {
    return 0.0f;
  }
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static bool gimbal_dm_read(const gimbal_dm_ch_t *ch, motor_fbpara_t *fb_out) {
  memset(fb_out, 0, sizeof(*fb_out));
  if ((ch == NULL) || (ch->motor == NULL)) {
    return false;
  }
  return dm_motor_get_feedback(ch->motor, fb_out, NULL) &&
         isfinite(fb_out->pos) && isfinite(fb_out->vel) &&
         isfinite(fb_out->tor);
}

static bool gimbal_dm_send(gimbal_dm_ch_t *ch, bool enable, bool fb_ready,
                           float pos, float vel, float kp, float kd,
                           float tor) {
  if ((ch == NULL) || (ch->can == NULL) || (ch->motor == NULL)) {
    return false;
  }
  if (!enable) {
    if (ch->enabled || !ch->startup_disabled) {
      dm_motor_disable(ch->can, ch->motor);
      ch->enabled = false;
      ch->startup_disabled = true;
      ch->tx_div_cnt = 0U;
    }
    return false;
  }
  if (!ch->enabled) {
    dm_motor_clear_para(ch->motor);
    dm_motor_enable(ch->can, ch->motor);
    ch->enabled = true;
    ch->startup_disabled = true;
    ch->tx_div_cnt = 0U;
    return false;
  }
  if (!fb_ready) {
    return false;
  }

  const uint16_t div = (ch->tx_divider > 0U) ? ch->tx_divider : 1U;
  if (ch->tx_div_cnt == 0U) {
    mit_ctrl(ch->can, ch->motor, ch->motor->id,
             gimbal_clampf(pos, -ch->motor->tmp.PMAX, ch->motor->tmp.PMAX),
             gimbal_clampf(vel, -ch->motor->tmp.VMAX, ch->motor->tmp.VMAX),
             gimbal_clampf(kp, KP_MIN, KP_MAX),
             gimbal_clampf(kd, KD_MIN, KD_MAX),
             gimbal_clampf(tor, -ch->motor->tmp.TMAX, ch->motor->tmp.TMAX));
    ch->tx_div_cnt = (uint16_t)(div - 1U);
  } else {
    --ch->tx_div_cnt;
  }
  return true;
}

err_t gimbal_control_init(void) {
  err_t res = OK;
  RM_UNUSED(res);

#if (CAN_DEV_ENABLE_GIMBAL_SY != 0U)
  /* 1. 小 Yaw：按需获取 CAN1 大疆总线并注册 GM6020（ID=1，独占 0x1FF，反馈 0x205） */
  res = can_device_acquire_dj_bus1(&gimbal_bus_);
  if (res != OK) {
    LOG_ERROR("云台计算", "CAN1 大疆总线按需注册失败 err=%d", (int)res);
    return res;
  }
  res = dj_motor_init(&gimbal_sy_motor_, gimbal_bus_, DJ_MOTOR_GM6020,
                      GIMBAL_SY_MOTOR_ID, GIMBAL_SY_MOTOR_REVERSED);
  if (res != OK) {
    LOG_ERROR("云台计算", "CAN1 小 Yaw GM6020(ID=%u) 注册失败 err=%d",
              (unsigned)GIMBAL_SY_MOTOR_ID, (int)res);
    return res;
  }
#endif

#if (CAN_DEV_ENABLE_GIMBAL_PITCH != 0U)
  /* 2. Pitch：在 CAN1 按需注册 DM4310（首次注册自动订阅 CAN1 达妙 RX 回调） */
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
  motor_t *pitch_motor = NULL;
  res = dm_motor_register(can1, &pitch_cfg, &pitch_motor);
  if (res != OK) {
    LOG_ERROR("云台计算", "CAN1 Pitch DM4310(0x%X/0x%X) 注册失败 err=%d",
              (unsigned)GIMBAL_PITCH_DM_CAN_ID,
              (unsigned)GIMBAL_PITCH_DM_MST_ID, (int)res);
    return res;
  }
  gimbal_pitch_ch_ = (gimbal_dm_ch_t){
      .can = can1,
      .motor = pitch_motor,
      .tx_divider = GIMBAL_PITCH_DM_TX_DIVIDER,
  };
#endif

#if (CAN_DEV_ENABLE_GIMBAL_BIG_YAW != 0U)
  /* 3. 大 Yaw：在 CAN2 按需注册 DM4310（首次注册自动订阅 CAN2 达妙 RX 回调） */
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
  motor_t *by_motor = NULL;
  res = dm_motor_register(can2, &by_cfg, &by_motor);
  if (res != OK) {
    LOG_ERROR("云台计算", "CAN2 大 Yaw DM4310(0x%X/0x%X) 注册失败 err=%d",
              (unsigned)GIMBAL_BY_DM_CAN_ID, (unsigned)GIMBAL_BY_DM_MST_ID,
              (int)res);
    return res;
  }
  gimbal_big_yaw_ch_ = (gimbal_dm_ch_t){
      .can = can2,
      .motor = by_motor,
      .tx_divider = GIMBAL_BY_DM_TX_DIVIDER,
  };
#endif

  gimbal_auto_init();
  LOG_DEBUG("云台计算", "云台电机按需注册完成 (SY=%u Pitch=%u BY=%u)",
            (unsigned)CAN_DEV_ENABLE_GIMBAL_SY,
            (unsigned)CAN_DEV_ENABLE_GIMBAL_PITCH,
            (unsigned)CAN_DEV_ENABLE_GIMBAL_BIG_YAW);
  return OK;
}

dj_motor_t *gimbal_get_sy_motor(void) {
  return gimbal_sy_motor_.initialized ? &gimbal_sy_motor_ : NULL;
}
motor_t *gimbal_get_pitch_motor(void) { return gimbal_pitch_ch_.motor; }
motor_t *gimbal_get_big_yaw_motor(void) { return gimbal_big_yaw_ch_.motor; }

void gimbal_hw_read_feedback(gimbal_hw_fb_t *out) {
  if (out == NULL) {
    return;
  }
  memset(out, 0, sizeof(*out));
  if ((gimbal_bus_ != NULL) && gimbal_bus_->initialized &&
      gimbal_sy_motor_.initialized) {
    const err_t ok = dj_motor_get_feedback(&gimbal_sy_motor_, &out->sy_fb);
    out->sy_online = (ok == OK) && out->sy_fb.valid;
  }
  out->pitch_fresh = gimbal_dm_read(&gimbal_pitch_ch_, &out->pitch_fb);
  out->by_fresh = gimbal_dm_read(&gimbal_big_yaw_ch_, &out->by_fb);
}

void gimbal_hw_apply_cmd(const gimbal_hw_cmd_t *cmd, const gimbal_hw_fb_t *fb) {
  if ((cmd == NULL) || (fb == NULL)) {
    return;
  }
  if ((gimbal_bus_ != NULL) && gimbal_bus_->initialized &&
      gimbal_sy_motor_.initialized) {
    const int16_t out_sy = (cmd->sy_enable && fb->sy_online) ? cmd->sy_cmd : 0;
    (void)dj_motor_set_command(&gimbal_sy_motor_, out_sy);
  }
  (void)gimbal_dm_send(&gimbal_pitch_ch_, cmd->pitch_enable, fb->pitch_fresh,
                       cmd->pitch_pos, cmd->pitch_vel, cmd->pitch_kp,
                       cmd->pitch_kd, cmd->pitch_tor);
  (void)gimbal_dm_send(&gimbal_big_yaw_ch_, cmd->by_enable, fb->by_fresh, 0.0f,
                       0.0f, 0.0f, cmd->by_kd, cmd->by_tor);
}

void gimbal_hw_stop(void) {
  if ((gimbal_bus_ != NULL) && gimbal_bus_->initialized &&
      gimbal_sy_motor_.initialized) {
    (void)dj_motor_zero_and_flush(gimbal_bus_, DJ_MOTOR_GROUP_1FF);
  }
  (void)gimbal_dm_send(&gimbal_pitch_ch_, false, false, 0.0f, 0.0f, 0.0f, 0.0f,
                       0.0f);
  (void)gimbal_dm_send(&gimbal_big_yaw_ch_, false, false, 0.0f, 0.0f, 0.0f,
                       0.0f, 0.0f);
}

bool gimbal_get_chassis_rel_yaw_rad(float *angle_rad_out) {
  if (angle_rad_out == NULL) {
    return false;
  }
  *angle_rad_out = 0.0f;

  /* TODO: 根据大 Yaw 零点与小 Yaw 编码器中位计算相对底盘车头偏航角。 */
  return false;
}

void Gimbal_Mode(void) {
  /* TODO: 读取 dr16_task_get() 与双 IMU（板载 BMI088 + CAN2 DM-IMU）执行云台控制。 */
  gimbal_hw_stop();
}
