/**
 * @file chassis_control.h
 * @brief 底盘控制解算接口（DR16 遥控器；CAN2 0x200 组：FL=4, FR=3, RL=2, RR=1）
 */
#pragma once

#include <stdint.h>

#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "motor_id_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 遥控 / 导航模式一键切换开关 ==================== */
#define CHASSIS_CTRL_MODE_RC (0U)       /* 纯遥控模式 */
#define CHASSIS_CTRL_MODE_AUTO_NAV (1U) /* 自动导航模式（视觉 SN/SX 接管） */
#ifndef CHASSIS_CTRL_MODE
#define CHASSIS_CTRL_MODE (CHASSIS_CTRL_MODE_RC)
#endif

/** 底盘电机索引枚举 */
typedef enum {
  CHASSIS_MOTOR_FL = 0, /**< 左前轮（CAN2 M3508 ID=4，反馈 0x204） */
  CHASSIS_MOTOR_FR = 1, /**< 右前轮（CAN2 M3508 ID=3，反馈 0x203） */
  CHASSIS_MOTOR_RL = 2, /**< 左后轮（CAN2 M3508 ID=2，反馈 0x202） */
  CHASSIS_MOTOR_RR = 3, /**< 右后轮（CAN2 M3508 ID=1，反馈 0x201） */
  CHASSIS_MOTOR_COUNT = 4
} chassis_motor_index_e;

typedef struct {
  float vx;
  float vy;
  float wz;
} chassis_control_command_t;

typedef struct {
  chassis_control_command_t command;
  float command_limit;
  uint8_t enabled;
} chassis_control_state_t;

/**
 * @brief 注册底盘 4 台 M3508 电机到 CAN2 dj_bus2（由 app/can_device 在 CAN_StartAll 前调用）
 * @return OK 成功；其他为错误码
 */
err_t chassis_control_init(void);

/**
 * @brief 获取已注册的底盘电机实例（索引越界返回 NULL）
 */
dj_motor_t *chassis_get_motor(chassis_motor_index_e index);

/**
 * @brief 应用底盘三轴速度指令（供 chassis_auto.c 复用底盘解算与电机下发）
 */
void chassis_hw_apply_velocity(float vx_cmd, float vy_cmd, float wz_cmd,
                               const char *operation);

/**
 * @brief 底盘安全刹停（清零指令并向 CAN2 0x200 发送全零电流帧）
 */
void chassis_hw_stop(void);

/**
 * @brief 底盘模式控制周期更新函数（在 chassis_task 中按 2 ms 周期调用）
 */
void Chassis_Mode(void);

#ifdef __cplusplus
}
#endif
