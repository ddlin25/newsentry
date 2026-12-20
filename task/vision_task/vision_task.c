#include "vision_task.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "imu_onboard_task.h"
#include "task.h"
#include "usb_device.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

// ==================== 视觉任务运行参数 ====================

#define VISION_TX_PERIOD_MS (10u)     //! 电控 -> 视觉姿态帧发送周期（ms，100Hz）
#define VISION_LOG_PERIOD_MS (1000u)  //! RTT 状态摘要打印周期（ms）
#define VISION_RTT_LOG_ENABLE (0u)    //! 1=每秒输出 RTT 视觉/导航收发摘要；0=关闭避免刷屏
#define VISION_DEG_TO_RAD (0.0174532925f)
#define VISION_RAD_TO_DEG (57.2957795f)

//! 全局视觉通信对象指针，供其他业务模块只读读取最新视觉/导航指令快照。
Vision_t *vision = NULL;

// ==================== 任务内部辅助函数 ====================

//! 从板载头部 BMI088 IMU 读取实时姿态快照，填充 43 字节 GimbalToVision 发送载荷。
static void VisionTask_FillTxFromOnboardImu(vision_tx_data_t *tx_out,
                                            const char **q_source_out) {
  *tx_out = (vision_tx_data_t){
      .mode = (uint8_t)VISION_TX_MODE_AUTO_AIM,
      .q = {1.0f, 0.0f, 0.0f, 0.0f},
      .yaw = 0.0f,
      .yaw_vel = 0.0f,
      .pitch = 0.0f,
      .pitch_vel = 0.0f,
      .bullet_speed = 0.0f,
      .bullet_count = 0u,
  };
  *q_source_out = "DEFAULT";

  const IMUOnboard_t *head_imu = imu_onboard_task_get();
  if (head_imu == NULL) {
    return;
  }

  imu_onboard_snapshot_t snap;
  if (!imu_onboard_get_snapshot(head_imu, &snap)) {
    return;
  }

  const bool quat_finite =
      isfinite(snap.data.q[0]) && isfinite(snap.data.q[1]) &&
      isfinite(snap.data.q[2]) && isfinite(snap.data.q[3]);
  const float quat_norm_sq =
      quat_finite ? ((snap.data.q[0] * snap.data.q[0]) +
                     (snap.data.q[1] * snap.data.q[1]) +
                     (snap.data.q[2] * snap.data.q[2]) +
                     (snap.data.q[3] * snap.data.q[3]))
                  : 0.0f;
  const bool quat_valid =
      quat_finite && (quat_norm_sq >= 0.25f) && (quat_norm_sq <= 4.0f);

  const bool euler_finite = isfinite(snap.data.roll) &&
                            isfinite(snap.data.pitch) &&
                            isfinite(snap.data.yaw);

  if (quat_valid) {
    const float inv_norm = 1.0f / sqrtf(quat_norm_sq);
    tx_out->q[0] = snap.data.q[0] * inv_norm;
    tx_out->q[1] = snap.data.q[1] * inv_norm;
    tx_out->q[2] = snap.data.q[2] * inv_norm;
    tx_out->q[3] = snap.data.q[3] * inv_norm;
    *q_source_out = "BMI088_QUAT";
  } else if (euler_finite) {
    Vision_EulerRadToQuat(snap.data.roll * VISION_DEG_TO_RAD,
                          snap.data.pitch * VISION_DEG_TO_RAD,
                          snap.data.yaw * VISION_DEG_TO_RAD, tx_out->q);
    *q_source_out = "BMI088_EULER";
  }

  if (euler_finite) {
    tx_out->yaw = snap.data.yaw * VISION_DEG_TO_RAD;
    tx_out->pitch = snap.data.pitch * VISION_DEG_TO_RAD;
  } else if (quat_valid) {
    Vision_QuatToYawPitchRad(tx_out->q, &tx_out->yaw, &tx_out->pitch);
  }

  if (isfinite(snap.data.gyro[2])) {
    tx_out->yaw_vel = snap.data.gyro[2];
  }
  if (isfinite(snap.data.gyro[1])) {
    tx_out->pitch_vel = snap.data.gyro[1];
  }
}

//! 周期性输出视觉/导航收发状态摘要到 RTT（定点整数格式，兼容 SEGGER RTT）。
static void VisionTask_LogStatus(const vision_tx_data_t *tx_data,
                                 const char *q_source) {
#if (VISION_RTT_LOG_ENABLE != 0u)
  vision_snapshot_t snap;
  vision_nav_snapshot_t nav_snap;
  (void)Vision_GetSnapshot(vision, &snap);
  (void)Vision_GetNavSnapshot(vision, &nav_snap);

  LOG_INFO("视觉TX",
           "mode=%u src=%s q_x1000=[%d,%d,%d,%d] yaw_deg_x100=%d "
           "pitch_deg_x100=%d yaw_vel_mrad=%d pitch_vel_mrad=%d",
           (unsigned)tx_data->mode, q_source,
           (int)(tx_data->q[0] * 1000.0f), (int)(tx_data->q[1] * 1000.0f),
           (int)(tx_data->q[2] * 1000.0f), (int)(tx_data->q[3] * 1000.0f),
           (int)(tx_data->yaw * VISION_RAD_TO_DEG * 100.0f),
           (int)(tx_data->pitch * VISION_RAD_TO_DEG * 100.0f),
           (int)(tx_data->yaw_vel * 1000.0f),
           (int)(tx_data->pitch_vel * 1000.0f));

  LOG_INFO("视觉RX",
           "online=%u mode=%u yaw_deg_x100=%d pitch_deg_x100=%d "
           "yaw_vel_mrad=%d pitch_vel_mrad=%d sp=%u sx=%u crc_err=%u inv=%u "
           "ovf=%u tx_ok=%u tx_err=%u",
           snap.online ? 1u : 0u, (unsigned)snap.data.mode,
           (int)(snap.data.yaw * VISION_RAD_TO_DEG * 100.0f),
           (int)(snap.data.pitch * VISION_RAD_TO_DEG * 100.0f),
           (int)(snap.data.yaw_vel * 1000.0f),
           (int)(snap.data.pitch_vel * 1000.0f),
           (unsigned)snap.stats.rx_gimbal_ok_count,
           (unsigned)snap.stats.rx_combined_ok_count,
           (unsigned)snap.stats.rx_crc_err_count,
           (unsigned)snap.stats.rx_invalid_count,
           (unsigned)snap.stats.rx_overflow_count,
           (unsigned)snap.stats.tx_ok_count,
           (unsigned)snap.stats.tx_err_count);

  LOG_INFO("导航RX",
           "online=%u mode=%u vx_mm_s=%d wz_mrad_s=%d sn=%u sx=%u",
           nav_snap.online ? 1u : 0u, (unsigned)nav_snap.data.mode,
           (int)(nav_snap.data.vx * 1000.0f),
           (int)(nav_snap.data.wz * 1000.0f),
           (unsigned)nav_snap.stats.rx_nav_ok_count,
           (unsigned)nav_snap.stats.rx_combined_ok_count);
#else
  RM_UNUSED(tx_data);
  RM_UNUSED(q_source);
#endif
}

// ==================== FreeRTOS 任务入口 ====================

//! 视觉 FreeRTOS 任务：通过 USB_OTG_FS CDC 实时解包视觉/导航指令并定周期发送云台姿态。
void vision_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("视觉任务", "任务开始初始化视觉通信 (USB_OTG_FS CDC)");
  static Vision_t vision_instance;
  err_t status = Vision_Init(&vision_instance, &hUsbDeviceFS);
  vision = &vision_instance;
  vision->thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = Vision_Start(vision);
  }
  if (status != OK) {
    LOG_ERROR("视觉任务", "USB CDC 视觉通信启动失败，错误码=%d", (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("视觉任务",
           "USB_OTG_FS CDC 视觉通信已启动，发送周期=%ums，离线超时=%ums",
           (unsigned)VISION_TX_PERIOD_MS, (unsigned)VISION_OFFLINE_TIMEOUT_MS);

  uint32_t next_tx_ms = HAL_GetTick();
  uint32_t last_tx_err_log_ms = 0u;
  uint32_t last_status_log_ms = 0u;
  bool status_logged = false;
  bool usb_connected_prev = false;
  err_t last_tx_error = OK;

  for (;;) {
    const uint32_t now_ms = HAL_GetTick();
    const int32_t remain_ms = (int32_t)(next_tx_ms - now_ms);
    if (remain_ms > 0) {
      Vision_Update(vision, (uint32_t)remain_ms);
      continue;
    }

    /* 到达发送时刻：先非阻塞排空最新 RX 字节，再视 USB 连接状态发送板载 BMI088 姿态帧。 */
    Vision_Update(vision, 0u);

    const bool usb_connected = Vision_IsUsbConnected(vision);
    if (usb_connected != usb_connected_prev) {
      if (usb_connected) {
        LOG_INFO("视觉任务", "USB CDC 上位机已连接");
      } else {
        LOG_WARN("视觉任务", "USB CDC 上位机未连接或已断开");
      }
      usb_connected_prev = usb_connected;
      last_tx_error = OK;
    }

    vision_tx_data_t tx_data;
    const char *q_source = "DEFAULT";
    VisionTask_FillTxFromOnboardImu(&tx_data, &q_source);

    if (usb_connected) {
      status = Vision_Send(vision, &tx_data);
      const uint32_t tx_done_ms = HAL_GetTick();
      if ((status != OK) &&
          ((status != last_tx_error) ||
           ((uint32_t)(tx_done_ms - last_tx_err_log_ms) >=
            VISION_LOG_PERIOD_MS))) {
        LOG_WARN("视觉任务", "USB CDC 视觉帧发送失败，错误码=%d", (int)status);
        last_tx_error = status;
        last_tx_err_log_ms = tx_done_ms;
      } else if (status == OK) {
        last_tx_error = OK;
      }
    }

    const uint32_t log_now_ms = HAL_GetTick();
    if (!status_logged ||
        ((uint32_t)(log_now_ms - last_status_log_ms) >= VISION_LOG_PERIOD_MS)) {
      VisionTask_LogStatus(&tx_data, q_source);
      last_status_log_ms = log_now_ms;
      status_logged = true;
    }

    next_tx_ms += VISION_TX_PERIOD_MS;
    if ((int32_t)(HAL_GetTick() - next_tx_ms) >= (int32_t)VISION_TX_PERIOD_MS) {
      next_tx_ms = HAL_GetTick() + VISION_TX_PERIOD_MS;
    }
  }
}
