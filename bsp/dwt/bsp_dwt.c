#include "bsp_dwt.h"

static DWT_Time_t SysTime;
static uint32_t CPU_FREQ_Hz = 0u;
static uint32_t CPU_FREQ_Hz_ms = 0u;
static uint32_t CPU_FREQ_Hz_us = 0u;
static uint32_t CYCCNT_RoundCount = 0u;
static uint32_t CYCCNT_LAST = 0u;

//! 原子读取当前 64 位扩展周期数，彻底消除任务/中断回绕竞态与 off-by-1 误差。
static uint64_t DWT_ReadCycles64(void) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t cnt_now = DWT->CYCCNT;
  if (cnt_now < CYCCNT_LAST) {
    ++CYCCNT_RoundCount;
  }
  CYCCNT_LAST = cnt_now;
  const uint64_t cycles =
      ((uint64_t)CYCCNT_RoundCount << 32u) | (uint64_t)cnt_now;
  if (primask == 0u) {
    __enable_irq();
  }
  return cycles;
}

void DWT_Init(uint32_t CPU_Freq_mHz) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  const uint32_t freq_hz =
      (CPU_Freq_mHz != 0u) ? (CPU_Freq_mHz * 1000000u) : SystemCoreClock;
  CPU_FREQ_Hz = (freq_hz != 0u) ? freq_hz : 168000000u;
  CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000u;
  CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000u;
  CYCCNT_RoundCount = 0u;
  CYCCNT_LAST = 0u;

  (void)DWT_ReadCycles64();
}

float DWT_GetDeltaT(uint32_t* cnt_last) {
  if ((cnt_last == NULL) || (CPU_FREQ_Hz == 0u)) {
    return 0.0f;
  }
  const uint32_t cnt_now = DWT->CYCCNT;
  const float dt = ((float)(cnt_now - *cnt_last)) / ((float)CPU_FREQ_Hz);
  *cnt_last = cnt_now;
  (void)DWT_ReadCycles64();
  return dt;
}

double DWT_GetDeltaT64(uint32_t* cnt_last) {
  if ((cnt_last == NULL) || (CPU_FREQ_Hz == 0u)) {
    return 0.0;
  }
  const uint32_t cnt_now = DWT->CYCCNT;
  const double dt = ((double)(cnt_now - *cnt_last)) / ((double)CPU_FREQ_Hz);
  *cnt_last = cnt_now;
  (void)DWT_ReadCycles64();
  return dt;
}

void DWT_SysTimeUpdate(void) {
  if (CPU_FREQ_Hz == 0u) {
    return;
  }
  const uint64_t cyccnt64 = DWT_ReadCycles64();
  const uint64_t sec = cyccnt64 / (uint64_t)CPU_FREQ_Hz;
  const uint64_t rem_sec = cyccnt64 - (sec * (uint64_t)CPU_FREQ_Hz);
  const uint32_t ms = (uint32_t)(rem_sec / (uint64_t)CPU_FREQ_Hz_ms);
  const uint64_t rem_ms = rem_sec - ((uint64_t)ms * (uint64_t)CPU_FREQ_Hz_ms);
  const uint32_t us = (uint32_t)(rem_ms / (uint64_t)CPU_FREQ_Hz_us);

  SysTime.s = (uint32_t)sec;
  SysTime.ms = (uint16_t)ms;
  SysTime.us = (uint16_t)us;
}

float DWT_GetTimeline_s(void) {
  DWT_SysTimeUpdate();
  return (float)SysTime.s + ((float)SysTime.ms * 0.001f) +
         ((float)SysTime.us * 0.000001f);
}

float DWT_GetTimeline_ms(void) {
  DWT_SysTimeUpdate();
  return ((float)SysTime.s * 1000.0f) + (float)SysTime.ms +
         ((float)SysTime.us * 0.001f);
}

uint64_t DWT_GetTimeline_us(void) {
  DWT_SysTimeUpdate();
  return ((uint64_t)SysTime.s * 1000000ULL) +
         ((uint64_t)SysTime.ms * 1000ULL) + (uint64_t)SysTime.us;
}

void DWT_Delay(float Delay) {
  if ((Delay <= 0.0f) || (CPU_FREQ_Hz == 0u)) {
    return;
  }
  const uint32_t tickstart = DWT->CYCCNT;
  const uint32_t wait_cycles = (uint32_t)(Delay * (float)CPU_FREQ_Hz);
  while ((uint32_t)(DWT->CYCCNT - tickstart) < wait_cycles) {
  }
}
