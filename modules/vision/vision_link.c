#include "vision_link.h"

#include <math.h>
#include <string.h>

#include "comp_crc16.h"
#include "comp_utils.h"

// ==================== 环形 FIFO 与对象状态 ====================

#define VISION_RX_FIFO_MASK (VISION_RX_FIFO_SIZE - 1u)
#define VISION_RX_WORK_BUF_SIZE \
  (VISION_RX_MAX_FRAME_SIZE + VISION_RX_BATCH_SIZE)

_Static_assert(sizeof(float) == sizeof(uint32_t),
               "Vision protocol requires 32-bit IEEE754 float");
_Static_assert((VISION_RX_FIFO_SIZE & VISION_RX_FIFO_MASK) == 0u,
               "VISION_RX_FIFO_SIZE must be a power of two");

static uint8_t vision_rx_fifo_[VISION_RX_FIFO_SIZE];
static volatile uint16_t rx_head_ = 0u;
static volatile uint16_t rx_tail_ = 0u;
static volatile bool rx_fifo_overflowed_ = false;
static volatile uint32_t rx_fifo_overflow_count_ = 0u;

static Vision_t *instance_ = NULL;

// ==================== 字节序与数据校验工具 ====================

//! 过滤非有限浮点数，避免 NaN/Inf 污染协议帧或控制环。
static float Vision_SanitizeFloat(float value) {
  return isfinite(value) ? value : 0.0f;
}

//! 按小端序写入 16 位无符号整数。
static void Vision_WriteU16LE(uint8_t *out, uint16_t value) {
  out[0] = (uint8_t)(value & 0xFFu);
  out[1] = (uint8_t)((value >> 8u) & 0xFFu);
}

//! 按小端序写入 32 位 IEEE754 浮点数。
static void Vision_WriteFloatLE(uint8_t *out, float value) {
  uint32_t bits = 0u;
  memcpy(&bits, &value, sizeof(bits));
  out[0] = (uint8_t)(bits & 0xFFu);
  out[1] = (uint8_t)((bits >> 8u) & 0xFFu);
  out[2] = (uint8_t)((bits >> 16u) & 0xFFu);
  out[3] = (uint8_t)((bits >> 24u) & 0xFFu);
}

//! 按小端序读取 32 位 IEEE754 浮点数。
static float Vision_ReadFloatLE(const uint8_t *in) {
  const uint32_t bits = ((uint32_t)in[0]) | ((uint32_t)in[1] << 8u) |
                        ((uint32_t)in[2] << 16u) | ((uint32_t)in[3] << 24u);
  float value = 0.0f;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

//! 检查当前时刻相对最近一帧有效接收是否仍在在线超时范围内。
//! 采用有符号差值，防止跨优先级抢占时 now_ms 落后 last_rx_ms 1 ms 发生无符号下溢误判离线。
static bool Vision_IsFresh(bool has_valid_rx, uint32_t last_rx_ms,
                           uint32_t now_ms) {
  return has_valid_rx &&
         ((int32_t)(now_ms - last_rx_ms) <= (int32_t)VISION_OFFLINE_TIMEOUT_MS);
}

//! 根据帧头第 2 字节判定协议帧总长；无法识别返回 0。
static size_t Vision_GetRxFrameLen(uint8_t head1) {
  switch (head1) {
    case VISION_FRAME_HEAD_GIMBAL:
      return VISION_RX_FRAME_SIZE;
    case VISION_FRAME_HEAD_NAV:
      return VISION_NAV_FRAME_SIZE;
    case VISION_FRAME_HEAD_COMBINED:
      return VISION_COMBINED_FRAME_SIZE;
    default:
      return 0u;
  }
}

// ==================== ISR 到任务环形 FIFO ====================

static uint16_t Vision_NextRxIndex(uint16_t index) {
  return (uint16_t)((index + 1u) & VISION_RX_FIFO_MASK);
}

static void Vision_PushRxByteFromISR(uint8_t byte) {
  const uint16_t head = rx_head_;
  const uint16_t next_head = Vision_NextRxIndex(head);

  if (next_head == rx_tail_) {
    rx_fifo_overflowed_ = true;  // 留一个空位区分 FIFO 空/满。
    ++rx_fifo_overflow_count_;
    return;
  }

  vision_rx_fifo_[head] = byte;
  rx_head_ = next_head;
}

static bool Vision_PopRxBatch(uint8_t *buf, uint16_t capacity,
                              uint16_t *count) {
  if ((buf == NULL) || (count == NULL) || (capacity == 0u)) {
    return false;
  }

  *count = 0u;
  taskENTER_CRITICAL();
  while ((rx_tail_ != rx_head_) && (*count < capacity)) {
    buf[*count] = vision_rx_fifo_[rx_tail_];
    rx_tail_ = Vision_NextRxIndex(rx_tail_);
    ++(*count);
  }
  taskEXIT_CRITICAL();

  return (*count > 0u);
}

static bool Vision_ConsumeRxOverflow(void) {
  taskENTER_CRITICAL();
  const bool overflowed = rx_fifo_overflowed_;
  rx_fifo_overflowed_ = false;
  taskEXIT_CRITICAL();
  return overflowed;
}

static void Vision_ClearRxFifo(void) {
  taskENTER_CRITICAL();
  rx_tail_ = rx_head_;
  taskEXIT_CRITICAL();
}

// ==================== 多帧流式解包（SP/SN/SX）与 43 字节打包 ====================

static void Vision_ResetParser(Vision_t *self) {
  if (self == NULL) {
    return;
  }
  self->rx_stash_len_ = 0u;
}

static bool Vision_DecodeGimbalPayload(const uint8_t *payload,
                                       vision_rx_data_t *out) {
  out->mode = payload[0];
  out->yaw = Vision_ReadFloatLE(&payload[1]);
  out->yaw_vel = Vision_ReadFloatLE(&payload[5]);
  out->yaw_acc = Vision_ReadFloatLE(&payload[9]);
  out->pitch = Vision_ReadFloatLE(&payload[13]);
  out->pitch_vel = Vision_ReadFloatLE(&payload[17]);
  out->pitch_acc = Vision_ReadFloatLE(&payload[21]);

  return (out->mode <= (uint8_t)VISION_RX_MODE_CTRL_FIRE) &&
         isfinite(out->yaw) && isfinite(out->yaw_vel) &&
         isfinite(out->yaw_acc) && isfinite(out->pitch) &&
         isfinite(out->pitch_vel) && isfinite(out->pitch_acc);
}

static bool Vision_DecodeNavPayload(const uint8_t *payload,
                                    vision_nav_data_t *out) {
  out->mode = payload[0];
  out->vx = Vision_ReadFloatLE(&payload[1]);
  out->wz = Vision_ReadFloatLE(&payload[5]);

  if ((out->mode > (uint8_t)VISION_NAV_MODE_ESTOP) || !isfinite(out->vx) ||
      !isfinite(out->wz)) {
    return false;
  }

  /* 协议约定：非 MOVE（0 停车 / 2 急停）时必须忽略 vx/wz 并刹停。 */
  if (out->mode != (uint8_t)VISION_NAV_MODE_MOVE) {
    out->vx = 0.0f;
    out->wz = 0.0f;
  }
  return true;
}

static void Vision_DispatchValidFrame(Vision_t *self, const uint8_t *frame) {
  const uint8_t head1 = frame[1];
  const uint32_t now_ms = HAL_GetTick();

  if (head1 == VISION_FRAME_HEAD_GIMBAL) {
    vision_rx_data_t gimbal_cmd;
    if (Vision_DecodeGimbalPayload(&frame[2], &gimbal_cmd)) {
      taskENTER_CRITICAL();
      self->rx_data = gimbal_cmd;
      self->has_valid_rx_ = true;
      self->last_rx_ms_ = now_ms;
      self->online_ = true;
      ++self->stats_.rx_ok_count;
      ++self->stats_.rx_gimbal_ok_count;
      taskEXIT_CRITICAL();
    } else {
      taskENTER_CRITICAL();
      ++self->stats_.rx_invalid_count;
      taskEXIT_CRITICAL();
    }
    return;
  }

  if (head1 == VISION_FRAME_HEAD_NAV) {
    vision_nav_data_t nav_cmd;
    if (Vision_DecodeNavPayload(&frame[2], &nav_cmd)) {
      taskENTER_CRITICAL();
      self->nav_data = nav_cmd;
      self->has_valid_nav_rx_ = true;
      self->last_nav_rx_ms_ = now_ms;
      self->nav_online_ = true;
      ++self->stats_.rx_ok_count;
      ++self->stats_.rx_nav_ok_count;
      taskEXIT_CRITICAL();
    } else {
      taskENTER_CRITICAL();
      ++self->stats_.rx_invalid_count;
      taskEXIT_CRITICAL();
    }
    return;
  }

  if (head1 == VISION_FRAME_HEAD_COMBINED) {
    vision_rx_data_t gimbal_cmd;
    vision_nav_data_t nav_cmd;
    if (Vision_DecodeGimbalPayload(&frame[2], &gimbal_cmd) &&
        Vision_DecodeNavPayload(&frame[27], &nav_cmd)) {
      taskENTER_CRITICAL();
      self->rx_data = gimbal_cmd;
      self->has_valid_rx_ = true;
      self->last_rx_ms_ = now_ms;
      self->online_ = true;
      self->nav_data = nav_cmd;
      self->has_valid_nav_rx_ = true;
      self->last_nav_rx_ms_ = now_ms;
      self->nav_online_ = true;
      ++self->stats_.rx_ok_count;
      ++self->stats_.rx_combined_ok_count;
      taskEXIT_CRITICAL();
    } else {
      taskENTER_CRITICAL();
      ++self->stats_.rx_invalid_count;
      taskEXIT_CRITICAL();
    }
  }
}

static void Vision_FeedBytes(Vision_t *self, const uint8_t *chunk,
                             size_t chunk_len) {
  if ((self == NULL) || (chunk == NULL) || (chunk_len == 0u)) {
    return;
  }

  uint8_t work_buf[VISION_RX_WORK_BUF_SIZE];
  size_t total = 0u;
  if (self->rx_stash_len_ > 0u) {
    const size_t stash_copy = (self->rx_stash_len_ < VISION_RX_MAX_FRAME_SIZE)
                                  ? self->rx_stash_len_
                                  : (VISION_RX_MAX_FRAME_SIZE - 1u);
    memcpy(work_buf, self->rx_stash_, stash_copy);
    total = stash_copy;
  }

  if (chunk_len > (sizeof(work_buf) - total)) {
    chunk_len = sizeof(work_buf) - total;
  }
  memcpy(work_buf + total, chunk, chunk_len);
  total += chunk_len;

  size_t pos = 0u;
  while (pos < total) {
    const size_t remain = total - pos;
    if (work_buf[pos] != VISION_FRAME_HEAD_0) {
      ++pos;
      continue;
    }
    if (remain < 2u) {
      break;
    }

    const size_t frame_len = Vision_GetRxFrameLen(work_buf[pos + 1u]);
    if (frame_len == 0u) {
      ++pos;
      continue;
    }
    if (remain < frame_len) {
      break;
    }

    if (!comp_crc16_verify(&work_buf[pos], frame_len)) {
      taskENTER_CRITICAL();
      ++self->stats_.rx_crc_err_count;
      taskEXIT_CRITICAL();
      ++pos;  // 假帧头：仅滑 1 字节重新同步，避免吞掉藏在内部的真帧。
      continue;
    }

    Vision_DispatchValidFrame(self, &work_buf[pos]);
    pos += frame_len;
  }

  const size_t leftover = total - pos;
  if (leftover > 0u) {
    const size_t stash_len = (leftover < VISION_RX_MAX_FRAME_SIZE)
                                 ? leftover
                                 : (VISION_RX_MAX_FRAME_SIZE - 1u);
    memcpy(self->rx_stash_, work_buf + (total - stash_len), stash_len);
    self->rx_stash_len_ = (uint16_t)stash_len;
  } else {
    self->rx_stash_len_ = 0u;
  }
}

static void Vision_PackTxFrame(const vision_tx_data_t *tx_data,
                               uint8_t frame[VISION_TX_FRAME_SIZE]) {
  float q[4] = {
      Vision_SanitizeFloat(tx_data->q[0]),
      Vision_SanitizeFloat(tx_data->q[1]),
      Vision_SanitizeFloat(tx_data->q[2]),
      Vision_SanitizeFloat(tx_data->q[3]),
  };
  const float norm_sq =
      (q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]);
  if (isfinite(norm_sq) && (norm_sq > 1e-6f)) {
    const float inv_norm = 1.0f / sqrtf(norm_sq);
    q[0] *= inv_norm;
    q[1] *= inv_norm;
    q[2] *= inv_norm;
    q[3] *= inv_norm;
  } else {
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
  }

  memset(frame, 0, VISION_TX_FRAME_SIZE);
  frame[0] = VISION_FRAME_HEAD_0;
  frame[1] = VISION_FRAME_HEAD_GIMBAL;
  frame[2] = tx_data->mode;
  Vision_WriteFloatLE(&frame[3], q[0]);
  Vision_WriteFloatLE(&frame[7], q[1]);
  Vision_WriteFloatLE(&frame[11], q[2]);
  Vision_WriteFloatLE(&frame[15], q[3]);
  Vision_WriteFloatLE(&frame[19], Vision_SanitizeFloat(tx_data->yaw));
  Vision_WriteFloatLE(&frame[23], Vision_SanitizeFloat(tx_data->yaw_vel));
  Vision_WriteFloatLE(&frame[27], Vision_SanitizeFloat(tx_data->pitch));
  Vision_WriteFloatLE(&frame[31], Vision_SanitizeFloat(tx_data->pitch_vel));
  Vision_WriteFloatLE(&frame[35], Vision_SanitizeFloat(tx_data->bullet_speed));
  Vision_WriteU16LE(&frame[39], tx_data->bullet_count);
  comp_crc16_append(frame, VISION_TX_FRAME_SIZE);
}

// ==================== USB CDC ISR 接收入口 ====================

//! USB CDC OUT 回调（OTG_FS 中断上下文）：写入环形 FIFO 并唤醒视觉任务解析。
static void Vision_RxCallback(uint8_t *data, size_t size) {
  if ((data == NULL) || (size == 0u)) {
    return;
  }

  for (size_t i = 0u; i < size; ++i) {
    Vision_PushRxByteFromISR(data[i]);
  }

  if ((instance_ != NULL) && (instance_->thread_alert != NULL)) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(instance_->thread_alert, SIGNAL_VISION_RAW_READY,
                       eSetBits, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

// ==================== 初始化与任务周期处理 ====================

err_t Vision_Init(Vision_t *self, USBD_HandleTypeDef *usb_handle) {
  if ((self == NULL) || (usb_handle == NULL)) {
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  rx_head_ = 0u;
  rx_tail_ = 0u;
  rx_fifo_overflowed_ = false;
  rx_fifo_overflow_count_ = 0u;

  self->init_error_ =
      STM32USB_Init(&self->usb_, usb_handle, Vision_RxCallback, NULL);
  instance_ = self;
  return self->init_error_;
}

err_t Vision_Start(Vision_t *self) {
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->init_error_ != OK) {
    return self->init_error_;
  }

  taskENTER_CRITICAL();
  rx_head_ = 0u;
  rx_tail_ = 0u;
  rx_fifo_overflowed_ = false;
  rx_fifo_overflow_count_ = 0u;
  taskEXIT_CRITICAL();
  Vision_ResetParser(self);
  self->usb_was_configured_ = STM32USB_IsConfigured(&self->usb_);
  self->started_ = true;
  return OK;
}

bool Vision_IsUsbConnected(const Vision_t *self) {
  if ((self == NULL) || !self->started_) {
    return false;
  }
  return STM32USB_IsConfigured(&self->usb_);
}

void Vision_Update(Vision_t *self, uint32_t timeout_ms) {
  if (self == NULL) {
    return;
  }

  (void)xTaskNotifyWait(0u, SIGNAL_VISION_RAW_READY, NULL,
                        pdMS_TO_TICKS(timeout_ms));

  const bool configured = STM32USB_IsConfigured(&self->usb_);
  if (self->usb_was_configured_ && !configured) {
    /* USB 断开或主机重新枚举时清理残余半包，避免重连后帧头错位。 */
    Vision_ClearRxFifo();
    Vision_ResetParser(self);
  }
  self->usb_was_configured_ = configured;

  if (Vision_ConsumeRxOverflow()) {
    Vision_ClearRxFifo();
    Vision_ResetParser(self);
  }

  uint8_t local_buf[VISION_RX_BATCH_SIZE];
  uint16_t count = 0u;
  while (Vision_PopRxBatch(local_buf, (uint16_t)sizeof(local_buf), &count)) {
    Vision_FeedBytes(self, local_buf, count);
  }

  if (Vision_ConsumeRxOverflow()) {
    Vision_ClearRxFifo();
    Vision_ResetParser(self);
  }

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  self->stats_.rx_overflow_count = rx_fifo_overflow_count_;
  if (!configured ||
      !Vision_IsFresh(self->has_valid_rx_, self->last_rx_ms_, now_ms)) {
    self->online_ = false;
    memset(&self->rx_data, 0, sizeof(self->rx_data));
  }
  if (!configured ||
      !Vision_IsFresh(self->has_valid_nav_rx_, self->last_nav_rx_ms_, now_ms)) {
    self->nav_online_ = false;
    memset(&self->nav_data, 0, sizeof(self->nav_data));
  }
  taskEXIT_CRITICAL();
}

// ==================== 公有接口 ====================

err_t Vision_Send(Vision_t *self, const vision_tx_data_t *tx_data) {
  if ((self == NULL) || (tx_data == NULL)) {
    return PTR_NULL;
  }
  if (!self->started_) {
    return STATE_ERR;
  }

  uint8_t frame[VISION_TX_FRAME_SIZE];
  Vision_PackTxFrame(tx_data, frame);

  const err_t status =
      STM32USB_Write(&self->usb_, frame, VISION_TX_FRAME_SIZE);
  taskENTER_CRITICAL();
  if (status == OK) {
    ++self->stats_.tx_ok_count;
  } else {
    ++self->stats_.tx_err_count;
  }
  taskEXIT_CRITICAL();
  return status;
}

bool Vision_GetSnapshot(const Vision_t *self, vision_snapshot_t *out) {
  if ((self == NULL) || (out == NULL)) {
    return false;
  }

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  const bool fresh =
      Vision_IsFresh(self->has_valid_rx_, self->last_rx_ms_, now_ms);
  out->online = fresh && self->online_;
  out->last_rx_ms = self->last_rx_ms_;
  out->stats = self->stats_;
  out->stats.rx_overflow_count = rx_fifo_overflow_count_;
  if (out->online) {
    out->data = self->rx_data;
  } else {
    memset(&out->data, 0, sizeof(out->data));
  }
  taskEXIT_CRITICAL();

  return out->online;
}

bool Vision_GetNavSnapshot(const Vision_t *self, vision_nav_snapshot_t *out) {
  if ((self == NULL) || (out == NULL)) {
    return false;
  }

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  const bool fresh =
      Vision_IsFresh(self->has_valid_nav_rx_, self->last_nav_rx_ms_, now_ms);
  out->online = fresh && self->nav_online_;
  out->last_rx_ms = self->last_nav_rx_ms_;
  out->stats = self->stats_;
  out->stats.rx_overflow_count = rx_fifo_overflow_count_;
  if (out->online) {
    out->data = self->nav_data;
    if (out->data.mode != (uint8_t)VISION_NAV_MODE_MOVE) {
      out->data.vx = 0.0f;
      out->data.wz = 0.0f;
    }
  } else {
    memset(&out->data, 0, sizeof(out->data));
  }
  taskEXIT_CRITICAL();

  return out->online;
}

void Vision_EulerRadToQuat(float roll_rad, float pitch_rad, float yaw_rad,
                           float q_out[4]) {
  if (q_out == NULL) {
    return;
  }

  const float cr = cosf(roll_rad * 0.5f);
  const float sr = sinf(roll_rad * 0.5f);
  const float cp = cosf(pitch_rad * 0.5f);
  const float sp = sinf(pitch_rad * 0.5f);
  const float cy = cosf(yaw_rad * 0.5f);
  const float sy = sinf(yaw_rad * 0.5f);

  q_out[0] = (cr * cp * cy) + (sr * sp * sy);
  q_out[1] = (sr * cp * cy) - (cr * sp * sy);
  q_out[2] = (cr * sp * cy) + (sr * cp * sy);
  q_out[3] = (cr * cp * sy) - (sr * sp * cy);
}

void Vision_QuatToYawPitchRad(const float q[4], float *yaw_rad,
                              float *pitch_rad) {
  if ((q == NULL) || (yaw_rad == NULL) || (pitch_rad == NULL)) {
    return;
  }

  const float w = q[0];
  const float x = q[1];
  const float y = q[2];
  const float z = q[3];
  float sinp = 2.0f * ((w * y) - (z * x));
  if (sinp > 1.0f) {
    sinp = 1.0f;
  } else if (sinp < -1.0f) {
    sinp = -1.0f;
  }
  *pitch_rad = asinf(sinp);
  *yaw_rad =
      atan2f(2.0f * ((w * z) + (x * y)), 1.0f - (2.0f * ((y * y) + (z * z))));
}
