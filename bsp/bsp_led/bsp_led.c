#include "bsp_led.h"

#include "bsp_gpio.h"
#include "main.h"

/* RM C 板原理图 Page 5：D12 RGB 共阳 LED 经 Q7/Q8/Q9 N-MOSFET 低侧驱动，高电平点亮。 */
static GPIO led_gpios[BSP_LED_COUNT];
static bool led_initialized = false;

static void bsp_led_ensure_init(void) {
  if (!led_initialized) {
    BSP_LED_Init();
  }
}

void BSP_LED_Init(void) {
  (void)GPIO_Init(&led_gpios[BSP_LED_RED], LED_R_GPIO_Port, LED_R_Pin,
                  (IRQn_Type)0);
  (void)GPIO_Init(&led_gpios[BSP_LED_GREEN], LED_G_GPIO_Port, LED_G_Pin,
                  (IRQn_Type)0);
  (void)GPIO_Init(&led_gpios[BSP_LED_BLUE], LED_B_GPIO_Port, LED_B_Pin,
                  (IRQn_Type)0);
  led_initialized = true;
  BSP_LED_Off();
}

void BSP_LED_Set(bsp_led_channel_e ch, bool on) {
  if (ch >= BSP_LED_COUNT) {
    return;
  }
  bsp_led_ensure_init();
  GPIO_Write(&led_gpios[ch], on);
}

void BSP_LED_Toggle(bsp_led_channel_e ch) {
  if (ch >= BSP_LED_COUNT) {
    return;
  }
  bsp_led_ensure_init();
  HAL_GPIO_TogglePin(led_gpios[ch].port, led_gpios[ch].pin);
}

void BSP_LED_SetRGB(bool r, bool g, bool b) {
  bsp_led_ensure_init();
  GPIO_Write(&led_gpios[BSP_LED_RED], r);
  GPIO_Write(&led_gpios[BSP_LED_GREEN], g);
  GPIO_Write(&led_gpios[BSP_LED_BLUE], b);
}

void BSP_LED_SetColor(bsp_led_color_e color) {
  BSP_LED_SetRGB(((uint8_t)color & (uint8_t)BSP_LED_COLOR_RED) != 0U,
                 ((uint8_t)color & (uint8_t)BSP_LED_COLOR_GREEN) != 0U,
                 ((uint8_t)color & (uint8_t)BSP_LED_COLOR_BLUE) != 0U);
}

void BSP_LED_Off(void) { BSP_LED_SetRGB(false, false, false); }

bool BSP_LED_Get(bsp_led_channel_e ch) {
  if (ch >= BSP_LED_COUNT) {
    return false;
  }
  bsp_led_ensure_init();
  return HAL_GPIO_ReadPin(led_gpios[ch].port, led_gpios[ch].pin) ==
         GPIO_PIN_SET;
}
