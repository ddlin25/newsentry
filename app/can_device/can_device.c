/**
 * @file can_device.c
 * @brief 全车 CAN 对象绑定、过滤器配置、按需设备注册与总线启动
 */
#include "can_device.h"

#include "bsp_log.h"
#include "can.h"
#include "main.h"
#if (CAN_DEV_ENABLE_CHASSIS != 0U)
#include "chassis_control.h"
#endif
#if (CAN_DEV_ENABLE_SHOOT != 0U)
#include "shoot_control.h"
#endif
#if (CAN_DEV_ENABLE_GIMBAL != 0U)
#include "gimbal_control.h"
#endif

/* CAN1 (PD0/PD1) 过滤器：接收所有帧，占用 Filter Bank 0~13 -> FIFO1 */
static const CAN_FilterTypeDef can1_filter = {
    .FilterMode = CAN_FILTERMODE_IDMASK,
    .FilterScale = CAN_FILTERSCALE_32BIT,
    .FilterIdHigh = 0x0000,
    .FilterIdLow = 0x0000,
    .FilterMaskIdHigh = 0x0000,
    .FilterMaskIdLow = 0x0000,
    .FilterFIFOAssignment = CAN_RX_FIFO1,
    .FilterActivation = ENABLE,
    .FilterBank = 0,
    .SlaveStartFilterBank = 14};

/* CAN2 (PB5/PB6) 过滤器：接收所有帧，占用 Filter Bank 14~27 -> FIFO0 */
static const CAN_FilterTypeDef can2_filter = {
    .FilterMode = CAN_FILTERMODE_IDMASK,
    .FilterScale = CAN_FILTERSCALE_32BIT,
    .FilterIdHigh = 0x0000,
    .FilterIdLow = 0x0000,
    .FilterMaskIdHigh = 0x0000,
    .FilterMaskIdLow = 0x0000,
    .FilterFIFOAssignment = CAN_RX_FIFO0,
    .FilterActivation = ENABLE,
    .FilterBank = 14,
    .SlaveStartFilterBank = 14};

static STM32CAN_t can1_instance;
static STM32CAN_t can2_instance;
static dj_motor_bus_t dj_bus1_instance;
static dj_motor_bus_t dj_bus2_instance;

#if (CAN_DEV_ENABLE_IMU_CAN != 0U)
static IMUCAN_t imu_can_instance;
static bool imu_can_registered;
#endif

static void can_device_check(err_t status) {
  if (status != OK) {
    Error_Handler();
  }
}

static err_t can_device_acquire_dj_bus(dj_motor_bus_t* bus, STM32CAN_t* can,
                                       dj_motor_bus_t** bus_out) {
  if ((bus == NULL) || (can == NULL) || (bus_out == NULL)) {
    return PTR_NULL;
  }
  if (!bus->initialized) {
    if (can->started_) {
      *bus_out = NULL;
      return STATE_ERR;
    }
    const err_t res = dj_motor_bus_init(bus, can);
    if (res != OK) {
      *bus_out = NULL;
      return res;
    }
  }
  *bus_out = bus;
  return OK;
}

void can_device_Init(void) {
  can_device_check(STM32CAN_Init(&can2_instance, &hcan2));
  can_device_check(STM32CAN_Init(&can1_instance, &hcan1));
  can_device_check(STM32CAN_ConfigFilter(&can1_instance, &can1_filter));
  can_device_check(STM32CAN_ConfigFilter(&can2_instance, &can2_filter));

  can_device_check(CAN_RegisterAllDevices());
  can_device_check(CAN_StartAll());
}

err_t CAN_RegisterAllDevices(void) {
  err_t status = OK;

  /* 仅清空达妙对象表，不预填 ID、不订阅任何 CAN RX 槽；具体电机由上层按需注册。 */
  dm_motor_init();

#if (CAN_DEV_ENABLE_IMU_CAN != 0U)
  imu_can_registered = false;
  status = imu_can_init(&imu_can_instance, &can2_instance, ROBOT_IMU_CAN_ID,
                        ROBOT_IMU_CAN_MST_ID);
  if (status != OK) {
    return status;
  }
  imu_can_registered = true;
#endif

#if (CAN_DEV_ENABLE_CHASSIS != 0U)
  status = chassis_control_init();
  if (status != OK) {
    return status;
  }
#endif

#if (CAN_DEV_ENABLE_SHOOT != 0U)
  status = shoot_control_init();
  if (status != OK) {
    return status;
  }
#endif

#if (CAN_DEV_ENABLE_GIMBAL != 0U)
  status = gimbal_control_init();
  if (status != OK) {
    return status;
  }
#endif

  LOG_INFO("CAN", "设备按需注册完成 CAN1订阅=%u/%u CAN2订阅=%u/%u",
           (unsigned)can1_instance.subscriber_count_,
           (unsigned)STM32CAN_RX_SUBSCRIBER_CAPACITY,
           (unsigned)can2_instance.subscriber_count_,
           (unsigned)STM32CAN_RX_SUBSCRIBER_CAPACITY);
  return status;
}

err_t can_device_acquire_dj_bus1(dj_motor_bus_t** bus_out) {
  return can_device_acquire_dj_bus(&dj_bus1_instance, &can1_instance, bus_out);
}

err_t can_device_acquire_dj_bus2(dj_motor_bus_t** bus_out) {
  return can_device_acquire_dj_bus(&dj_bus2_instance, &can2_instance, bus_out);
}

STM32CAN_t* can_device_get_can1(void) { return &can1_instance; }
STM32CAN_t* can_device_get_can2(void) { return &can2_instance; }

IMUCAN_t* can_device_get_imu(void) {
#if (CAN_DEV_ENABLE_IMU_CAN != 0U)
  return imu_can_registered ? &imu_can_instance : NULL;
#else
  return NULL;
#endif
}

dj_motor_bus_t* can_device_get_dj_bus1(void) {
  return dj_bus1_instance.initialized ? &dj_bus1_instance : NULL;
}

dj_motor_bus_t* can_device_get_dj_bus2(void) {
  return dj_bus2_instance.initialized ? &dj_bus2_instance : NULL;
}

err_t CAN_StartAll(void) {
  err_t status = STM32CAN_Start(&can1_instance);
  if (status != OK) {
    return status;
  }
  return STM32CAN_Start(&can2_instance);
}
