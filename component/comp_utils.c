/*
 * comp_utils.c - 基础断言与数学工具实现
 */
#include "comp_utils.h"

#include <math.h>
#include <string.h>

#include "bsp_log.h"
#include "stm32f4xx.h"

float inv_sqrtf(float x) {
  return 1.0f / sqrtf(x);
}

float abs_clampf(float x, float limit) {
  const float abs_limit = fabsf(limit);
  if (x > abs_limit) {
    return abs_limit;
  }
  if (x < -abs_limit) {
    return -abs_limit;
  }
  return x;
}

void clampf(float *origin, float lo, float hi) {
  ASSERT(origin != NULL);
  ASSERT(hi >= lo);
  if (*origin < lo) {
    *origin = lo;
  } else if (*origin > hi) {
    *origin = hi;
  }
}

float signf(float x) {
  if (x > 0.0f) {
    return 1.0f;
  }
  if (x < 0.0f) {
    return -1.0f;
  }
  return 0.0f;
}

float circle_error(float sp, float fb, float range) {
  float error = sp - fb;
  if (range > 0.0f) {
    error = fmodf(error, range);
    const float half_range = range * 0.5f;
    if (error > half_range) {
      error -= range;
    } else if (error < -half_range) {
      error += range;
    }
  }
  return error;
}

void circle_add(float *origin, float delta, float range) {
  ASSERT(origin != NULL);
  float out = *origin + delta;
  if (range > 0.0f) {
    out = fmodf(out, range);
    if (out < 0.0f) {
      out += range;
    }
  }
  *origin = out;
}

void circle_reverse(float *origin) {
  ASSERT(origin != NULL);
  *origin = -(*origin) + M_2PI;
}

void verify_failed(const char *file, uint32_t line) {
#if BSP_LOG_ENABLED
  (void)LOG_ERROR("verify", "verify_failed at %s:%lu", file,
                  (unsigned long)line);
#else
  RM_UNUSED(file);
  RM_UNUSED(line);
#endif
  __disable_irq();
  for (;;) {
  }
}
