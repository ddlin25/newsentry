#include "dr16.h"

#include <stdalign.h>
#include <string.h>

#include "comp_utils.h"

static alignas(32) uint8_t
    dma_buffer_[BSP_UART_DMA_ALIGN_UP(DR16_FRAME_SIZE * 2U)] BSP_UART_DMA_SECTION;
static uint8_t dr16_rx_buffer_[DR16_FRAME_SIZE];
static uint8_t dr16_frame_accumulator_[DR16_FRAME_SIZE];
static size_t dr16_frame_accumulator_size_ = 0U;
static uint32_t dr16_last_rx_error_count_ = 0U;
static volatile bool frame_ready_ = false;
static DR16_t *instance_ = NULL;

static bool DR16_DataCorrupted(const dr16_data_t *dr16) {
  ASSERT(dr16 != NULL);

  if ((dr16->ch_r_x < DR16_CH_VALUE_MIN) || (dr16->ch_r_x > DR16_CH_VALUE_MAX))
    return true;
  if ((dr16->ch_r_y < DR16_CH_VALUE_MIN) || (dr16->ch_r_y > DR16_CH_VALUE_MAX))
    return true;
  if ((dr16->ch_l_x < DR16_CH_VALUE_MIN) || (dr16->ch_l_x > DR16_CH_VALUE_MAX))
    return true;
  if ((dr16->ch_l_y < DR16_CH_VALUE_MIN) || (dr16->ch_l_y > DR16_CH_VALUE_MAX))
    return true;
  if ((dr16->sw_l == CMD_SW_ERR) || (dr16->sw_r == CMD_SW_ERR))
    return true;

  return false;
}

static err_t DR16_ParseRc(const dr16_data_t *dr16, cmd_rc_t *rc) {
  if ((dr16 == NULL) || (rc == NULL)) {
    return PTR_NULL;
  }
  if (DR16_DataCorrupted(dr16)) {
    return FAILED;
  }

  memset(rc, 0, sizeof(*rc));

  const float full_range = (float)(DR16_CH_VALUE_MAX - DR16_CH_VALUE_MIN);

  rc->ch.r.x = 2.0f * ((float)dr16->ch_r_x - DR16_CH_VALUE_MID) / full_range;
  rc->ch.r.y = 2.0f * ((float)dr16->ch_r_y - DR16_CH_VALUE_MID) / full_range;
  rc->ch.l.x = 2.0f * ((float)dr16->ch_l_x - DR16_CH_VALUE_MID) / full_range;
  rc->ch.l.y = 2.0f * ((float)dr16->ch_l_y - DR16_CH_VALUE_MID) / full_range;

  rc->sw_l = (cmd_switch_pos_t)dr16->sw_l;
  rc->sw_r = (cmd_switch_pos_t)dr16->sw_r;

  rc->mouse.x = dr16->x;
  rc->mouse.y = dr16->y;
  rc->mouse.z = dr16->z;
  rc->mouse.click.l = dr16->press_l;
  rc->mouse.click.r = dr16->press_r;

  rc->key = dr16->key;
  rc->res = dr16->res;
  if ((dr16->res >= DR16_CH_VALUE_MIN) && (dr16->res <= DR16_CH_VALUE_MAX)) {
    float ch_res = 2.0f * ((float)dr16->res - DR16_CH_VALUE_MID) / full_range;
    clampf(&ch_res, -1.0f, 1.0f);
    rc->ch_res = ch_res;
  } else {
    rc->ch_res = 0.0f;
  }

  return OK;
}

static bool DR16_FrameLooksValid(const uint8_t *data) {
  if (data == NULL) {
    return false;
  }
  dr16_data_t candidate;
  memcpy(&candidate, data, sizeof(candidate));
  return !DR16_DataCorrupted(&candidate);
}

static void DR16_RxCallback(uint8_t *data, size_t size) {
  if ((data == NULL) || (size == 0U)) {
    return;
  }

  if (instance_ != NULL) {
    const uint32_t rx_err_count = STM32UART_GetRxErrorCount(&instance_->uart_);
    if (rx_err_count != dr16_last_rx_error_count_) {
      dr16_last_rx_error_count_ = rx_err_count;
      dr16_frame_accumulator_size_ = 0U;
    }
  }

  for (size_t index = 0U; index < size; ++index) {
    dr16_frame_accumulator_[dr16_frame_accumulator_size_++] = data[index];

    if (dr16_frame_accumulator_size_ < DR16_FRAME_SIZE) {
      continue;
    }

    if (DR16_FrameLooksValid(dr16_frame_accumulator_)) {
      memcpy(dr16_rx_buffer_, dr16_frame_accumulator_, DR16_FRAME_SIZE);
      frame_ready_ = true;

      if ((instance_ != NULL) && (instance_->thread_alert != NULL)) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xTaskNotifyFromISR(instance_->thread_alert, SIGNAL_DR16_RAW_READY,
                           eSetBits, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
      }
      dr16_frame_accumulator_size_ = 0U;
    } else {
      memmove(dr16_frame_accumulator_, dr16_frame_accumulator_ + 1U,
              DR16_FRAME_SIZE - 1U);
      dr16_frame_accumulator_size_ = DR16_FRAME_SIZE - 1U;
    }
  }
}

err_t DR16_Init(DR16_t *self, UART_HandleTypeDef *uart_handle) {
  if (self == NULL) {
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  dr16_frame_accumulator_size_ = 0U;
  dr16_last_rx_error_count_ = 0U;
  frame_ready_ = false;
  self->switch_required = pdFALSE;
  self->online_ = false;
  self->init_error_ = STM32UART_Init(
      &self->uart_, uart_handle,
      (BSP_UART_RawData_t){dma_buffer_, sizeof(dma_buffer_)}, DR16_RxCallback);
  instance_ = self;
  return self->init_error_;
}

err_t DR16_Start(DR16_t *self) {
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->init_error_ != OK) {
    return self->init_error_;
  }
  return STM32UART_SetRxDMA(&self->uart_);
}

void DR16_Update(DR16_t *self, uint32_t timeout_ms) {
  if (self == NULL) {
    return;
  }

  uint32_t notify_value = 0;
  (void)xTaskNotifyWait(0U, SIGNAL_DR16_RAW_READY, &notify_value,
                        pdMS_TO_TICKS(timeout_ms));

  taskENTER_CRITICAL();
  bool ready = frame_ready_;
  if (ready) {
    memcpy(&self->dr16_data_, dr16_rx_buffer_, DR16_FRAME_SIZE);
    frame_ready_ = false;
  }
  taskEXIT_CRITICAL();

  cmd_rc_t parsed_cmd;
  bool online = false;
  if (ready && (DR16_ParseRc(&self->dr16_data_, &parsed_cmd) == OK)) {
    online = true;
  } else {
    memset(&parsed_cmd, 0, sizeof(parsed_cmd));
  }

  taskENTER_CRITICAL();
  self->online_ = online;
  self->dr16_cmd = parsed_cmd;
  taskEXIT_CRITICAL();

  if (STM32UART_GetLastError(&self->uart_) != OK) {
    taskENTER_CRITICAL();
    dr16_frame_accumulator_size_ = 0U;
    dr16_last_rx_error_count_ = STM32UART_GetRxErrorCount(&self->uart_);
    taskEXIT_CRITICAL();
    (void)STM32UART_RestartRxDMA(&self->uart_);
  }
}

bool DR16_GetSnapshot(const DR16_t *self, cmd_rc_t *cmd_out) {
  if ((self == NULL) || (cmd_out == NULL)) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool online = self->online_;
  if (online) {
    *cmd_out = self->dr16_cmd;
  } else {
    memset(cmd_out, 0, sizeof(*cmd_out));
  }
  taskEXIT_CRITICAL();
  return online;
}
