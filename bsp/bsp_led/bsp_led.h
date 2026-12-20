#pragma once

/**
 * @file bsp_led.h
 * @brief RM 开发板 C 型板载 RGB 指示灯驱动（PH12=R / PH11=G / PH10=B，N-MOSFET 高电平点亮）
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  BSP_LED_RED = 0,
  BSP_LED_GREEN,
  BSP_LED_BLUE,
  BSP_LED_COUNT
} bsp_led_channel_e;

typedef enum {
  BSP_LED_COLOR_OFF = 0x00U,
  BSP_LED_COLOR_RED = 0x01U,
  BSP_LED_COLOR_GREEN = 0x02U,
  BSP_LED_COLOR_BLUE = 0x04U,
  BSP_LED_COLOR_YELLOW = BSP_LED_COLOR_RED | BSP_LED_COLOR_GREEN,
  BSP_LED_COLOR_PURPLE = BSP_LED_COLOR_RED | BSP_LED_COLOR_BLUE,
  BSP_LED_COLOR_CYAN = BSP_LED_COLOR_GREEN | BSP_LED_COLOR_BLUE,
  BSP_LED_COLOR_WHITE =
      BSP_LED_COLOR_RED | BSP_LED_COLOR_GREEN | BSP_LED_COLOR_BLUE
} bsp_led_color_e;

//! 初始化板载 RGB 指示灯 GPIO 句柄并默认熄灭所有通道。
void BSP_LED_Init(void);

//! 控制单个指示灯通道开关（on=true 点亮，on=false 熄灭）。
void BSP_LED_Set(bsp_led_channel_e ch, bool on);

//! 翻转单个指示灯通道状态。
void BSP_LED_Toggle(bsp_led_channel_e ch);

//! 同时设置红、绿、蓝三通道开关状态。
void BSP_LED_SetRGB(bool r, bool g, bool b);

//! 按颜色枚举设置 RGB 组合颜色。
void BSP_LED_SetColor(bsp_led_color_e color);

//! 熄灭全部 RGB 指示灯。
void BSP_LED_Off(void);

//! 读取单个指示灯通道当前是否点亮。
bool BSP_LED_Get(bsp_led_channel_e ch);

#ifdef __cplusplus
}
#endif
