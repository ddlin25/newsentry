/**
 * @file gimbal_control.h
 * @brief 云台控制解算接口（VT13 遥控器；CAN1 小 Yaw GM6020 ID=1 + Pitch DM4310 0x10/0x20，CAN2 大 Yaw DM4310 0x21/0x50）
 */
#pragma once

#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"
#include "motor_id_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 注册云台三轴电机（CAN1 小 Yaw GM6020 ID=1、CAN1 Pitch DM4310、CAN2 大 Yaw DM4310）
 * @return OK 成功；其他为错误码
 */
err_t gimbal_control_init(void);

dj_motor_t *gimbal_get_sy_motor(void);
motor_t *gimbal_get_pitch_motor(void);
motor_t *gimbal_get_big_yaw_motor(void);

/**
 * @brief 云台三轴安全停机（小 Yaw 0x1FF 清零 + Pitch / 大 Yaw 达妙失能）
 */
void gimbal_hw_stop(void);

/**
 * @brief 云台模式控制周期更新函数（在 gimbal_task 中按 2 ms 周期调用）
 */
void Gimbal_Mode(void);

#ifdef __cplusplus
}
#endif
