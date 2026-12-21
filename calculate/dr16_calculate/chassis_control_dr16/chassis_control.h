/**
 * @file chassis_control.h
 * @brief 底盘底层速度控制驱动接口（DR16；CAN2 0x200 组：FL=4, FR=3, RL=2, RR=1）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "motor_id_config.h"
#include "pid_incremental.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 底盘电机索引枚举，固定 [FL, FR, RL, RR] */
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
  uint8_t enabled;
} chassis_control_state_t;

/** 扁平调试观测结构体（供 Live Watch / Ozone / J-Scope 直接查看，不刷 RTT） */
typedef struct {
  float target[CHASSIS_MOTOR_COUNT];  /**< 四轮目标转子转速 [FL, FR, RL, RR] (RPM) */
  int16_t speed[CHASSIS_MOTOR_COUNT]; /**< 四轮实际转子转速 (RPM) */
  int16_t cmd[CHASSIS_MOTOR_COUNT];   /**< 四轮最终下发电流指令 */
  float vx;                           /**< 目标 vx (RPM 当量) */
  float vy;                           /**< 目标 vy (RPM 当量) */
  float wz;                           /**< 目标 wz (RPM 当量) */
  uint8_t enabled;                    /**< 驱动使能状态 */
} chassis_dbg_t;

extern volatile chassis_dbg_t g_chassis_dbg;

/**
 * @brief 注册底盘 4 台 M3508 电机到 CAN2 dj_bus2（由 app/can_device 在 CAN_StartAll 前调用）
 */
err_t chassis_control_init(void);

/**
 * @brief 初始化底盘四轮速度环 PID 与动力学默认配置（在 chassis_task 启动时调用）
 */
void chassis_speed_pid_init(void);

/**
 * @brief 获取已注册的底盘电机实例（索引越界或未初始化返回 NULL）
 */
dj_motor_t *chassis_get_motor(chassis_motor_index_e index);

/**
 * @brief 获取底盘四轮速度环增量式 PID 实例（索引越界返回 NULL）
 */
pid_inc_t *chassis_get_speed_pid(chassis_motor_index_e index);

/**
 * @brief 预留云台跟随接口：设置归一化云台偏航误差（范围限幅到 [-1.0, 1.0]）
 */
void chassis_set_gimbal_yaw_norm(float yaw_norm);

/**
 * @brief 预留云台跟随接口：开关云台跟随模式（false=右摇杆直控 wz；true=跟随云台偏航）
 */
void chassis_set_follow_mode(bool enable);

/**
 * @brief 底层三轴速度下发接口（逆解 -> 四轮等比限幅 -> 速度环 PID -> CAN2 0x200）
 */
void chassis_hw_apply_velocity(float vx_cmd, float vy_cmd, float wz_cmd,
                               const char *operation);

/**
 * @brief 底层安全刹停（复位四轮速度环 PID 并向 CAN2 0x200 发送全零电流帧）
 */
void chassis_hw_stop(void);

/**
 * @brief 底盘模式周期入口（MID 档直控三轴速度，DOWN 档小陀螺，UP 档或离线自动刹停）
 */
void Chassis_Mode(void);

#ifdef __cplusplus
}
#endif
