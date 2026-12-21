/**
 * @file chassis_dynamics.h
 * @brief 底盘运动学逆解、质心偏置补偿与姿态重力前馈接口
 */
#ifndef APP_CHASSIS_DYNAMICS_H
#define APP_CHASSIS_DYNAMICS_H

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_DYNAMICS_WHEEL_COUNT (4U)
#define CHASSIS_COM_GAIN_MAX (3.0f) /* 偏心补偿强度上限 */

/**
 * @brief 底盘质心偏置与单轮微调参数（尺寸单位统一为 m）
 *
 * 坐标系：+X 前，+Y 左，+wz 顺时针
 *   dx_m > 0：质心偏前；dx_m < 0：质心偏后
 *   dy_m > 0：质心偏左；dy_m < 0：质心偏右
 *   com_gain：偏心补偿强度 [0.0f, CHASSIS_COM_GAIN_MAX]（0.0f 关闭偏心，保持完全对称）
 *   k_trim：  单轮物理微调系数 [0.05f, 1.0f]，顺序固定 [FL, FR, RL, RR]
 */
typedef struct {
  float half_wheelbase_m; /* 前后半轴距 Lx (m) */
  float half_track_m;     /* 左右半轮距 Ly (m) */
  float dx_m;             /* 质心 X 偏移 (m) */
  float dy_m;             /* 质心 Y 偏移 (m) */
  float com_gain;         /* 偏心补偿强度（0.0f 表示关闭） */
  float k_trim[CHASSIS_DYNAMICS_WHEEL_COUNT];
} chassis_dynamics_config_t;

/**
 * @brief 配置质心偏置与单轮微调参数（未调用时默认对称、com_gain = 0、k_trim 全 1）
 */
void chassis_dynamics_set_config(const chassis_dynamics_config_t *cfg);

/**
 * @brief 更新底盘姿态角（rad），用于重力前馈补偿
 */
void chassis_dynamics_set_attitude(float yaw, float pitch, float roll,
                                   float motor_yaw, float motor_pitch);

/**
 * @brief 麦克纳姆轮运动学逆解（输出顺序固定 [FL, FR, RL, RR] = [4, 3, 2, 1]）
 *
 * 沿用原 sentry 实车验证符号矩阵（+X 前，+Y 左，+wz 顺时针）：
 *   FL(4) = -s*vx - s*vy + wz
 *   FR(3) = +s*vx - s*vy + wz
 *   RL(2) = -s*vx + s*vy + wz
 *   RR(1) = +s*vx + s*vy + wz
 */
void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float out[CHASSIS_DYNAMICS_WHEEL_COUNT]);

/**
 * @brief 计算各轮坡道重力补偿前馈电流（未调用 set_attitude 时自然输出全 0）
 */
void chassis_dynamics_feedforward(
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* APP_CHASSIS_DYNAMICS_H */
