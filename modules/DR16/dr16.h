#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "bsp_uart.h"
#include "comp_cmd.h"
#include "comp_def.h"
#include "task.h"

// ==================== DR16 协议常量 ====================

#define DR16_FRAME_SIZE (18u)          //! DR16 DBUS 一帧固定 18 字节
#define DR16_OFFLINE_TIMEOUT_MS (50u)  //! 超过该时间未收到新帧则认为遥控器离线（约 3.5 帧）

#define DR16_CH_VALUE_MIN (364u)       //! 摇杆原始值最小值
#define DR16_CH_VALUE_MID (1024u)      //! 摇杆原始值中值
#define DR16_CH_VALUE_MAX (1684u)      //! 摇杆原始值最大值

#ifdef __cplusplus
extern "C" {
#endif

//! DR16 原始帧位域映射（严格 18 字节）。
typedef struct __attribute__((packed)) {
  uint16_t ch_r_x : 11;
  uint16_t ch_r_y : 11;
  uint16_t ch_l_x : 11;
  uint16_t ch_l_y : 11;
  uint8_t sw_r : 2;
  uint8_t sw_l : 2;
  int16_t x;
  int16_t y;
  int16_t z;
  uint8_t press_l;
  uint8_t press_r;
  uint16_t key;
  uint16_t res;
} dr16_data_t;

#if defined(__cplusplus)
static_assert(sizeof(dr16_data_t) == DR16_FRAME_SIZE,
              "DR16 raw layout must remain 18 bytes");
#else
_Static_assert(sizeof(dr16_data_t) == DR16_FRAME_SIZE,
               "DR16 raw layout must remain 18 bytes");
#endif

typedef struct {
  TaskHandle_t thread_alert;
  BaseType_t switch_required;
  cmd_rc_t dr16_cmd;
  bool online_;
  STM32UART_t uart_;
  err_t init_error_;
  dr16_data_t dr16_data_;
} DR16_t;

err_t DR16_Init(DR16_t *self, UART_HandleTypeDef *uart_handle);
err_t DR16_Start(DR16_t *self);
void DR16_Update(DR16_t *self, uint32_t timeout_ms);
//! 临界区安全拷贝当前遥控器指令快照，返回是否在线。
bool DR16_GetSnapshot(const DR16_t *self, cmd_rc_t *cmd_out);

#ifdef __cplusplus
}
#endif
