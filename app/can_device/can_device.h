/**
 * @file can_device.h
 * @brief 全车 CAN 总线与设备集中初始化及按需注册入口（参考原 sentry app/can_device 分层）
 */
#pragma once

#include "bsp_can.h"
#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"
#include "imu_can.h"
#include "motor_id_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 RM C 板 CAN1(PD0/PD1) / CAN2(PB5/PB6)、过滤器、按需注册已启用设备并启动总线。
 *
 * 须在 RTOS 调度器启动前调用一次；任一步骤失败即进入 Error_Handler()：
 * 1. STM32CAN_Init(CAN1/CAN2) + 过滤器配置；
 * 2. CAN_RegisterAllDevices()：按 motor_id_config.h 中的 CAN_DEV_ENABLE_* 开关按需注册设备；
 *    未启用的协议总线（DJI/DM）与设备（IMU/电机）不注册 ID，也不占用 CAN RX 订阅槽；
 * 3. CAN_StartAll()：启动 CAN1/CAN2 与 RX FIFO 中断并锁定订阅表。
 */
void can_device_Init(void);

err_t CAN_RegisterAllDevices(void);
err_t CAN_StartAll(void);

/**
 * @brief 按需获取并初始化 CAN1/CAN2 唯一的大疆电机协议总线（须在 CAN_StartAll 前调用，幂等）。
 *
 * 仅在首次被调用时执行 dj_motor_bus_init() 并占用 1 个 CAN RX 订阅槽；
 * 后续模块复用同一总线实例，不重复占槽且共享同总线 ID/槽位冲突检查。
 */
err_t can_device_acquire_dj_bus1(dj_motor_bus_t** bus_out);
err_t can_device_acquire_dj_bus2(dj_motor_bus_t** bus_out);

STM32CAN_t* can_device_get_can1(void);
STM32CAN_t* can_device_get_can2(void);
/** 若未启用或未注册则返回 NULL。 */
IMUCAN_t* can_device_get_imu(void);
/** 若尚未被任何模块按需获取则返回 NULL。 */
dj_motor_bus_t* can_device_get_dj_bus1(void);
dj_motor_bus_t* can_device_get_dj_bus2(void);

#ifdef __cplusplus
}
#endif
