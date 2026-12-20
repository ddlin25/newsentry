/**
 * @file motor_id_config.h
 * @brief 全车电机与 CAN 设备 ID 统一映射表（对齐原实车硬件分配）
 *
 * ==================== CAN1（PD0/PD1，Filter 0 -> FIFO1）====================
 * | 机构     | 角色       | 型号       | 控制组 / 命令 ID | 反馈 ID | 设备 ID | 方向 reversed |
 * | :------- | :--------- | :--------- | :--------------- | :------ | :------ | :------------ |
 * | 发射     | 右摩擦轮   | M3508      | 0x200 (槽 0)     | 0x201   | 1       | true          |
 * | 发射     | 左摩擦轮   | M3508      | 0x200 (槽 1)     | 0x202   | 2       | false         |
 * | 发射     | 拨弹盘     | M2006      | 0x200 (槽 2)     | 0x203   | 3       | false         |
 * | 云台     | 小 Yaw     | GM6020     | 0x1FF (槽 0)     | 0x205   | 1       | false         |
 * | 云台     | Pitch      | DM4310     | 0x10 (MIT)       | 0x20    | Motor1  | -             |
 * | 预留 DM  | Motor3~6   | DM         | 未预注册         | 未预注册| 按需注册| -             |
 *
 * ==================== CAN2（PB5/PB6，Filter 14 -> FIFO0）===================
 * | 机构     | 角色       | 型号       | 控制组 / 命令 ID | 反馈 ID | 设备 ID | 方向 reversed |
 * | :------- | :--------- | :--------- | :--------------- | :------ | :------ | :------------ |
 * | 底盘     | 右后轮 RR  | M3508      | 0x200 (槽 0)     | 0x201   | 1       | false         |
 * | 底盘     | 左后轮 RL  | M3508      | 0x200 (槽 1)     | 0x202   | 2       | false         |
 * | 底盘     | 右前轮 FR  | M3508      | 0x200 (槽 2)     | 0x203   | 3       | false         |
 * | 底盘     | 左前轮 FL  | M3508      | 0x200 (槽 3)     | 0x204   | 4       | false         |
 * | 云台     | 大 Yaw     | DM4310     | 0x21 (MIT)       | 0x50    | Motor2  | -             |
 * | 传感器   | CAN2 陀螺仪| DM-IMU     | 0x01 / 0x6FF     | 0x11    | imu_can | -             |
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== CAN 设备按需注册开关（0=不注册且不占 RX 槽） ==================== */
#ifndef CAN_DEV_ENABLE_IMU_CAN
#define CAN_DEV_ENABLE_IMU_CAN (1U) /* CAN2 DM-IMU（关掉可释放 1 个 CAN2 RX 槽） */
#endif
#ifndef CAN_DEV_ENABLE_CHASSIS
#define CAN_DEV_ENABLE_CHASSIS (1U) /* 底盘 4xM3508（CAN2） */
#endif
#ifndef CAN_DEV_ENABLE_SHOOT
#define CAN_DEV_ENABLE_SHOOT (1U) /* 发射 2xM3508 + 1xM2006（CAN1） */
#endif
#ifndef CAN_DEV_ENABLE_GIMBAL
#define CAN_DEV_ENABLE_GIMBAL (1U) /* 云台三轴总开关（细粒度见下） */
#endif

#ifndef CAN_DEV_ENABLE_GIMBAL_SY
#define CAN_DEV_ENABLE_GIMBAL_SY (1U) /* CAN1 小 Yaw GM6020 */
#endif
#ifndef CAN_DEV_ENABLE_GIMBAL_PITCH
#define CAN_DEV_ENABLE_GIMBAL_PITCH (1U) /* CAN1 Pitch DM4310 */
#endif
#ifndef CAN_DEV_ENABLE_GIMBAL_BIG_YAW
#define CAN_DEV_ENABLE_GIMBAL_BIG_YAW (1U) /* CAN2 大 Yaw DM4310 */
#endif

/* ==================== 底盘电机（CAN2，控制组 0x200） ==================== */
#define CHASSIS_MOTOR_FL_ID (4U) /* 左前轮 M3508，反馈 0x204 */
#define CHASSIS_MOTOR_FR_ID (3U) /* 右前轮 M3508，反馈 0x203 */
#define CHASSIS_MOTOR_RL_ID (2U) /* 左后轮 M3508，反馈 0x202 */
#define CHASSIS_MOTOR_RR_ID (1U) /* 右后轮 M3508，反馈 0x201 */

#define CHASSIS_MOTOR_FL_REVERSED (false)
#define CHASSIS_MOTOR_FR_REVERSED (false)
#define CHASSIS_MOTOR_RL_REVERSED (false)
#define CHASSIS_MOTOR_RR_REVERSED (false)

/* ==================== 发射电机（CAN1，控制组 0x200） ==================== */
#define SHOOT_MOTOR_FRIC_R_ID (1U)  /* 右摩擦轮 M3508，反馈 0x201 */
#define SHOOT_MOTOR_FRIC_L_ID (2U)  /* 左摩擦轮 M3508，反馈 0x202 */
#define SHOOT_MOTOR_TRIGGER_ID (3U) /* 拨弹电机 M2006，反馈 0x203 */

#define SHOOT_MOTOR_FRIC_R_REVERSED (true)
#define SHOOT_MOTOR_FRIC_L_REVERSED (false)
#define SHOOT_MOTOR_TRIGGER_REVERSED (false)

/* ==================== 云台小 Yaw（CAN1，控制组 0x1FF） ==================== */
#define GIMBAL_SY_MOTOR_ID (1U) /* 小 Yaw GM6020（电压环），反馈 0x205 */
#define GIMBAL_SY_MOTOR_REVERSED (false)

/* ==================== 云台达妙电机（唯一数据源，由 dm_motor_register 写入） ==================== */
#define GIMBAL_PITCH_DM_INDEX (Motor1) /* Pitch DM4310，挂 CAN1 */
#define GIMBAL_PITCH_DM_CAN_ID (0x10U)
#define GIMBAL_PITCH_DM_MST_ID (0x20U)
#define GIMBAL_PITCH_DM_PMAX (3.141592f)
#define GIMBAL_PITCH_DM_VMAX (30.0f)
#define GIMBAL_PITCH_DM_TMAX (10.0f)
#define GIMBAL_PITCH_DM_TX_DIVIDER (1U)

#define GIMBAL_BY_DM_INDEX (Motor2) /* 大 Yaw DM4310，挂 CAN2 */
#define GIMBAL_BY_DM_CAN_ID (0x21U)
#define GIMBAL_BY_DM_MST_ID (0x50U)
#define GIMBAL_BY_DM_PMAX (3.141592f)
#define GIMBAL_BY_DM_VMAX (30.0f)
#define GIMBAL_BY_DM_TMAX (10.0f)
#define GIMBAL_BY_DM_TX_DIVIDER (2U)

/* ==================== CAN2 陀螺仪 ==================== */
#define ROBOT_IMU_CAN_ID (0x01U)
#define ROBOT_IMU_CAN_MST_ID (0x11U)

#ifdef __cplusplus
}
#endif
