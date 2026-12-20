/**
 * @file gimbal_control.h
 * @brief 云台控制解算接口（DR16 遥控器；CAN1 小 Yaw GM6020 ID=1 + Pitch DM4310 0x10/0x20，CAN2 大 Yaw DM4310 0x21/0x50）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"
#include "motor_id_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 遥控 / 自动模式一键切换开关 ==================== */
#define GIMBAL_CTRL_MODE_RC (0U)       /* 纯遥控模式 */
#define GIMBAL_CTRL_MODE_AUTO_IMU (1U) /* 自动模式（巡逻扫描 + 视觉自瞄） */
#ifndef GIMBAL_CTRL_MODE
#define GIMBAL_CTRL_MODE (GIMBAL_CTRL_MODE_RC)
#endif

#ifndef GIMBAL_AUTO_REQUIRE_RC
#define GIMBAL_AUTO_REQUIRE_RC (1U)
#endif

/** 供同目录 gimbal_auto.c 复用已注册云台电机的轻量反馈结构 */
typedef struct {
  bool sy_online;
  dj_motor_feedback_t sy_fb;
  bool pitch_fresh;
  motor_fbpara_t pitch_fb;
  bool by_fresh;
  motor_fbpara_t by_fb;
} gimbal_hw_fb_t;

/** 供同目录 gimbal_auto.c 复用的云台电机命令结构 */
typedef struct {
  bool sy_enable;
  int16_t sy_cmd;
  bool pitch_enable;
  float pitch_pos;
  float pitch_vel;
  float pitch_kp;
  float pitch_kd;
  float pitch_tor;
  bool by_enable;
  float by_kd;
  float by_tor;
} gimbal_hw_cmd_t;

/**
 * @brief 注册云台三轴电机（CAN1 小 Yaw GM6020 ID=1、CAN1 Pitch DM4310、CAN2 大 Yaw DM4310）
 * @return OK 成功；其他为错误码
 */
err_t gimbal_control_init(void);

dj_motor_t *gimbal_get_sy_motor(void);
motor_t *gimbal_get_pitch_motor(void);
motor_t *gimbal_get_big_yaw_motor(void);

void gimbal_hw_read_feedback(gimbal_hw_fb_t *out);
void gimbal_hw_apply_cmd(const gimbal_hw_cmd_t *cmd, const gimbal_hw_fb_t *fb);
void gimbal_hw_stop(void);

/**
 * @brief 读取枪口相对底盘车头的总偏航角（rad，CCW 为正，范围 (-pi, pi]）
 */
bool gimbal_get_chassis_rel_yaw_rad(float *angle_rad_out);

/**
 * @brief 云台模式控制周期更新函数（在 gimbal_task 中按 2 ms 周期调用）
 */
void Gimbal_Mode(void);

#ifdef __cplusplus
}
#endif
