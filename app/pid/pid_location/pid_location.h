/**
 * @file pid_location.h
 * @brief 位置式 PID 控制器接口（基于 new_world 重构版并修复初始化/死区/抗饱和/超时保护）
 */
#ifndef PID_LOCATION_H
#define PID_LOCATION_H

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PID_DT_MIN_S
#define PID_DT_MIN_S (1e-6f) /* 最小有效采样间隔（s），防止除以 0 */
#endif

#ifndef PID_DT_MAX_S
#define PID_DT_MAX_S (0.05f) /* 最大有效采样间隔（s），防断点/挂起恢复飞车 */
#endif

/* 位置式 PID 改进功能位掩码（可按位或 | 组合） */
typedef enum {
  PID_LOC_IMPROVE_NONE = 0x00U,
  PID_LOC_IMPROVE_INTEGRAL_LIMIT = 0x01U,            /* 积分限幅 + 条件积分抗饱和 */
  PID_LOC_IMPROVE_DERIVATIVE_ON_MEASUREMENT = 0x02U, /* 微分先行（防目标阶跃冲击） */
  PID_LOC_IMPROVE_TRAPEZOID_INTEGRAL = 0x04U,        /* 梯形积分 */
  PID_LOC_IMPROVE_OUTPUT_FILTER = 0x08U,             /* 输出一阶低通滤波 */
  PID_LOC_IMPROVE_CHANGING_INTEGRATION_RATE = 0x10U, /* 变速积分（积分分离） */
  PID_LOC_IMPROVE_DERIVATIVE_FILTER = 0x20U,         /* 微分项一阶低通滤波 */
} pid_loc_improve_e;

/* 位置式 PID 配置参数 */
typedef struct {
  float kp;
  float ki;
  float kd;
  float max_out;  /* 总输出限幅 (> 0) */
  float deadband; /* 误差死区 (>= 0；0 表示关闭死区) */

  uint32_t improve;        /* pid_loc_improve_e 按位或组合 */
  float integral_limit;    /* 积分限幅（开启 INTEGRAL_LIMIT 时须 > 0） */
  float coef_a;            /* 变速积分衰减区间宽 A（开启变速积分时须 > 0） */
  float coef_b;            /* 变速积分满额区间 B (>= 0) */
  float output_lpf_rc;     /* 输出低通 RC = 1 / (2*pi*fc) (>= 0) */
  float derivative_lpf_rc; /* 微分低通 RC (>= 0) */
} pid_loc_cfg_t;

/* 位置式 PID 运行实例 */
typedef struct {
  pid_loc_cfg_t cfg;

  float target;
  float measure;
  float last_measure;
  float err;
  float last_err;

  float p_out;
  float i_out;
  float i_term;
  float d_out;
  float last_d_out;

  float out;
  float last_out;

  uint32_t dwt_cnt;
  float dt;
  bool has_last;
  bool initialized;
} pid_loc_t;

/**
 * @brief 初始化位置式 PID 实例并校验参数、清零运行状态、打下 DWT 时间戳。
 * @return OK 成功；空指针返回 PTR_NULL；参数非法返回 ARG_ERR。
 */
err_t pid_loc_init(pid_loc_t *pid, const pid_loc_cfg_t *cfg);

/**
 * @brief 复位运行时状态（急停、离线恢复、切模式时调用，保留 cfg 配置参数）。
 */
void pid_loc_reset(pid_loc_t *pid);

/**
 * @brief 执行一拍位置式 PID 计算（内部通过 DWT_GetDeltaT 自动测量 dt）。
 */
float pid_loc_calc(pid_loc_t *pid, float target, float measure);

#ifdef __cplusplus
}
#endif

#endif /* PID_LOCATION_H */
