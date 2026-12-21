/**
 * @file pid_incremental.h
 * @brief 增量式 PID 控制器接口（基于 new_world 重构版并修复输出滤波增益衰减/前馈量纲/超时保护）
 */
#ifndef PID_INCREMENTAL_H
#define PID_INCREMENTAL_H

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

/* 增量式 PID 改进功能位掩码（独立前缀，可与 pid_location.h 同时引用） */
typedef enum {
  PID_INC_IMPROVE_NONE = 0x00U,
  PID_INC_IMPROVE_INTEGRAL_LIMIT = 0x01U,            /* 单步积分增量限幅 + 饱和冻结 */
  PID_INC_IMPROVE_DERIVATIVE_ON_MEASUREMENT = 0x02U, /* 微分先行（测量值二阶差分） */
  PID_INC_IMPROVE_TRAPEZOID_INTEGRAL = 0x04U,        /* 梯形积分 */
  PID_INC_IMPROVE_FEEDFORWARD = 0x08U,               /* 目标比例前馈（ΔFF = Kf * Δtarget） */
  PID_INC_IMPROVE_OUTPUT_FILTER = 0x10U,             /* 总输出一阶低通滤波（不衰减环路增益） */
  PID_INC_IMPROVE_CHANGING_INTEGRATION_RATE = 0x20U, /* 变速积分 */
  PID_INC_IMPROVE_DERIVATIVE_FILTER = 0x40U,         /* 微分项一阶低通滤波 */
} pid_inc_improve_e;

/* 增量式 PID 配置参数 */
typedef struct {
  float kp;
  float ki;
  float kd;
  float max_out;  /* 总输出限幅 (> 0) */
  float deadband; /* 误差死区 (>= 0；0 表示关闭死区) */

  uint32_t improve;        /* pid_inc_improve_e 按位或组合 */
  float integral_limit;    /* 单步积分增量限幅（开启 INTEGRAL_LIMIT 时须 > 0） */
  float coef_a;            /* 变速积分衰减区间宽 A（开启变速积分时须 > 0） */
  float coef_b;            /* 变速积分满额区间 B (>= 0) */
  float output_lpf_rc;     /* 输出低通 RC (>= 0) */
  float derivative_lpf_rc; /* 微分低通 RC (>= 0) */
  float kf;                /* 目标比例前馈系数（总前馈等效 Kf * target） */
  float feedforward_max;   /* 单步前馈增量限幅 (>= 0；0 表示不单独限幅) */
} pid_inc_cfg_t;

/* 增量式 PID 运行实例 */
typedef struct {
  pid_inc_cfg_t cfg;

  float target;
  float last_target;
  float measure;
  float last_measure;
  float last2_measure;

  float err;
  float last_err;
  float last2_err;

  float p_inc;
  float i_inc;
  float d_inc;
  float last_d_inc;
  float out_inc;

  float last_raw_out; /* 未经输出滤波的内部累加总输出，避免 LPF 衰减环路增益 */
  float out;
  float last_out;

  uint32_t dwt_cnt;
  float dt;
  uint8_t sample_cnt;
  bool initialized;
} pid_inc_t;

/**
 * @brief 初始化增量式 PID 实例并校验参数、清零运行状态、打下 DWT 时间戳。
 * @return OK 成功；空指针返回 PTR_NULL；参数非法返回 ARG_ERR。
 */
err_t pid_inc_init(pid_inc_t *pid, const pid_inc_cfg_t *cfg);

/**
 * @brief 复位运行时状态（急停、离线恢复、切模式时调用，保留 cfg 配置参数）。
 */
void pid_inc_reset(pid_inc_t *pid);

/**
 * @brief 执行一拍增量式 PID 计算（内部通过 DWT_GetDeltaT 自动测量 dt）。
 */
float pid_inc_calc(pid_inc_t *pid, float target, float measure);

#ifdef __cplusplus
}
#endif

#endif /* PID_INCREMENTAL_H */
