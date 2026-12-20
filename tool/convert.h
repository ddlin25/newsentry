#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 将浮点数限幅后线性量化为指定位宽的无符号整数（供 DM 电机/IMU 使用）。
 */
int float_to_uint(float x_float, float x_min, float x_max, int bits);

/**
 * @brief 将指定位宽的无符号整数线性反量化为浮点数。
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits);

#ifdef __cplusplus
}
#endif
