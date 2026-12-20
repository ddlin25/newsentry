#include "convert.h"

#include <math.h>

int float_to_uint(float x_float, float x_min, float x_max, int bits) {
  if ((bits <= 0) || (bits > 30)) {
    return 0;
  }
  const float span = x_max - x_min;
  if (!(span > 0.0f) || !isfinite(x_float)) {
    return 0;
  }
  if (x_float < x_min) {
    x_float = x_min;
  } else if (x_float > x_max) {
    x_float = x_max;
  }
  const float max_int = (float)((1u << (unsigned)bits) - 1u);
  return (int)((x_float - x_min) * max_int / span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits) {
  if ((bits <= 0) || (bits > 30)) {
    return x_min;
  }
  const float span = x_max - x_min;
  const float max_int = (float)((1u << (unsigned)bits) - 1u);
  return ((float)x_int) * span / max_int + x_min;
}
