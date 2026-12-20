/**
 * @file shoot_control.h
 * @brief 发射机构控制解算接口（DR16 遥控器；CAN1 0x200 组：右摩擦=1, 左摩擦=2, 拨弹=3）
 */
#pragma once

#include <stdint.h>

#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "motor_id_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 发射机构电机索引枚举（面向枪口正方向） */
typedef enum {
  SHOOT_MOTOR_FRIC_R = 0,  /**< 右摩擦轮（CAN1 M3508 ID=1，reversed=true，反馈 0x201） */
  SHOOT_MOTOR_FRIC_L = 1,  /**< 左摩擦轮（CAN1 M3508 ID=2，reversed=false，反馈 0x202） */
  SHOOT_MOTOR_TRIGGER = 2, /**< 拨弹电机（CAN1 M2006 ID=3，reversed=false，反馈 0x203） */
  SHOOT_MOTOR_COUNT = 3
} shoot_motor_index_e;

/**
 * @brief 注册发射 3 台电机到 CAN1 dj_bus1（由 app/can_device 在 CAN_StartAll 前调用）
 * @return OK 成功；其他为错误码
 */
err_t shoot_control_init(void);

/**
 * @brief 获取已注册的发射电机实例（索引越界返回 NULL）
 */
dj_motor_t *shoot_get_motor(shoot_motor_index_e index);

/**
 * @brief 发射机构安全停机（向 CAN1 0x200 发送全零电流帧）
 */
void shoot_hw_stop(void);

/**
 * @brief 发射模式控制周期更新函数（在 shoot_task 中按 2 ms 周期调用）
 */
void Shoot_Mode(void);

#ifdef __cplusplus
}
#endif
