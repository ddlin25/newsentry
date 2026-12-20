/*
 * comp_utils.h - 基础断言与数学工具
 */
#pragma once

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef M_2PI
#define M_2PI 6.28318530717958647692f
#endif

/* MCU_DEBUG_BUILD 由 CMake Debug 配置注入，禁止在头文件里手工定义。 */

#ifndef MAX
#define MAX(a, b)           \
  ({                        \
    __typeof__(a) _a = (a); \
    __typeof__(b) _b = (b); \
    _a > _b ? _a : _b;      \
  })
#endif

#ifndef MIN
#define MIN(a, b)           \
  ({                        \
    __typeof__(a) _a = (a); \
    __typeof__(b) _b = (b); \
    _a < _b ? _a : _b;      \
  })
#endif

#ifdef MCU_DEBUG_BUILD
#define ASSERT(expr)                     \
  do {                                   \
    if (!(expr)) {                       \
      verify_failed(__FILE__, __LINE__); \
    }                                    \
  } while (0)
#else
#define ASSERT(expr) ((void)(0))
#endif

#ifdef MCU_DEBUG_BUILD
#define VERIFY(expr)                     \
  do {                                   \
    if (!(expr)) {                       \
      verify_failed(__FILE__, __LINE__); \
    }                                    \
  } while (0)
#else
#define VERIFY(expr) ((void)(expr))
#endif

#ifndef RM_UNUSED
#define RM_UNUSED(X) ((void)(X))
#endif

#ifndef CONTAINER_OF
#define CONTAINER_OF(ptr, type, member)               \
  ({                                                  \
    const typeof(((type*)0)->member)* __mptr = (ptr); \
    (type*)((char*)__mptr - offsetof(type, member));  \
  })
#endif

#ifndef ARRAY_LEN
#define ARRAY_LEN(array) (sizeof((array)) / sizeof(*(array)))
#endif

#ifdef __cplusplus
extern "C" {
#endif

float inv_sqrtf(float x);
float abs_clampf(float x, float limit);
void clampf(float* origin, float lo, float hi);
float signf(float x);
float circle_error(float sp, float fb, float range);
void circle_add(float* origin, float delta, float range);
void circle_reverse(float* origin);
void verify_failed(const char* file, uint32_t line);

#ifdef __cplusplus
}
#endif
