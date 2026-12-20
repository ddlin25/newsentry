/**
 * @file dm_motor_ctrl.h
 * @brief 达妙电机对象管理、反馈路由与参数读取接口。
 *
 * 本层管理六个电机对象，订阅 bsp_can 接收回调，并在中断回调中完成实时反馈解析和
 * 参数帧快照。任务上下文通过 read_all_motor_data() 推进参数轮询状态机。
 */
#pragma once

#include "bsp_can.h"
#include "convert.h"
#include "dm_motor_drv.h"
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 六个预定义达妙电机对象。
 * @note 下标使用 motor_num 枚举中的 Motor1 至 Motor6。
 */
extern motor_t motor[num];

/**
 * @brief 32 bit 浮点数、无符号整数和原始字节的共享存储表示。
 *
 * 用于按达妙寄存器协议的原始字节序在 float 与 uint32_t 之间重解释数据，不进行
 * 数值类型转换。当前实现面向 STM32 小端平台。
 */
typedef union {
  float f_val;    ///< 32 bit IEEE 754 单精度浮点表示
  uint32_t u_val; ///< 32 bit 无符号整数表示
  uint8_t b_val[4]; ///< 四字节原始表示，索引 0 为最低地址字节
} float_type_u;

/**
 * @brief 单个达妙电机的按需注册配置。
 */
typedef struct {
  motor_num index; /**< 全局 motor[] 槽位（Motor1..Motor6） */
  uint16_t id;     /**< 电机命令基础标准帧 ID（1..0x7FF，未加模式偏移） */
  uint16_t mst_id; /**< 电机反馈标准帧 ID（1..0x7FF） */
  mode_e mode;     /**< 控制模式（mit_mode / pos_mode / spd_mode / psi_mode） */
  float pmax;      /**< MIT 位置映射上限（rad，须 > 0） */
  float vmax;      /**< MIT 速度映射上限（rad/s，须 > 0） */
  float tmax;      /**< MIT 扭矩映射上限（N·m，须 > 0） */
} dm_motor_config_t;

/**
 * @brief 清空六个达妙电机对象、总线绑定表及参数快照。
 *
 * 仅做状态清零，不写入任何默认 ID，也不订阅任何 CAN RX 回调；
 * 实际使用的电机请通过 dm_motor_register() 按需注册。
 */
void dm_motor_init(void);

/**
 * @brief 在指定 CAN 总线上按需注册单个达妙电机，并自动订阅该总线 RX 回调（幂等）。
 * @param can 已初始化但尚未 Start 的 BSP CAN 设备。
 * @param cfg 电机槽位、ID、模式与 MIT 映射范围配置（不可为 NULL）。
 * @param out_motor 可选输出指针，成功时返回 &motor[cfg->index]。
 * @return OK 成功；PTR_NULL / STATE_ERR（已 Start 或槽位已占）/ ARG_ERR（ID 非法或同总线冲突）/
 *         FULL（CAN 订阅槽已满）。失败时不修改电机表。
 */
err_t dm_motor_register(STM32CAN_t *can, const dm_motor_config_t *cfg,
                        motor_t **out_motor);

/**
 * @brief 消费参数反馈快照，并按 read_flag 请求下一项寄存器。
 * @param hcan 已初始化的 BSP CAN 设备。
 * @param motor 待读取参数的电机对象。
 *
 * @note 应在任务上下文周期调用，不应在 CAN 中断回调中调用。函数每次最多处理一个
 *       已完成快照并发出一个新的寄存器读取命令。
 */
void read_all_motor_data(STM32CAN_t *hcan, motor_t *motor);

/**
 * @brief 解析一帧寄存器反馈并更新电机参数镜像。
 * @param motor 接收参数结果的电机对象。
 * @param data 长度至少为 8 字节、命令字为 0x33 的寄存器反馈数据区。
 *
 * read_flag 决定本次返回值写入哪个 esc_inf_t 成员；解析完成后自动推进到下一步，
 * 最后一项完成时把 read_flag 清零。
 */
void receive_motor_data(motor_t *motor, const uint8_t *data);

/**
 * @brief 把本模块的 CAN 接收回调订阅到指定 BSP CAN 设备（幂等，通常由 dm_motor_register 自动调用）。
 * @param can 已初始化的 BSP CAN 设备。
 * @return OK 表示订阅成功；can 为 NULL 时返回 PTR_NULL；其他错误码由
 *         STM32CAN_SubscribeRx() 透传。
 *
 * 订阅后仅接收 11 bit 标准数据帧，并按 dm_motor_register() 绑定的总线与 mst_id 路由。
 */
err_t dm_motor_attach_can(STM32CAN_t *can);

/**
 * @brief 把本模块的 CAN2 接收回调订阅到指定 BSP CAN 设备（与 dm_motor_attach_can 等价，保留兼容）。
 */
err_t dm_motor_attach_can2(STM32CAN_t *can);

/**
 * @brief 原子拷贝指定达妙电机的实时反馈与时间戳。
 * @return 已收到过实时反馈返回 true，否则返回 false。
 */
bool dm_motor_get_feedback(const motor_t *target, motor_fbpara_t *para_out,
                           uint32_t *tick_out);

// CAN 接收回调的函数类型由 bsp_can.h 统一声明，本头文件只公开订阅入口。

/**
 * @brief 把浮点位置映射为 MIT 协议的 16 bit 无符号整数。
 * @param pos_float 待映射的位置值。
 * @param p_max 位置上限。
 * @param p_min 位置下限。
 * @return 量化后的整数值。
 */
int read_dm_motor_pos(float pos_float, float p_max, float p_min);

/**
 * @brief 把浮点速度映射为 MIT 协议的 12 bit 无符号整数。
 * @param vel_float 待映射的速度值。
 * @param v_max 速度上限。
 * @param v_min 速度下限。
 * @return 量化后的整数值。
 */
int read_dm_motor_vel(float vel_float, float v_max, float v_min);

/**
 * @brief 把浮点扭矩映射为 MIT 协议的 12 bit 无符号整数。
 * @param tor_float 待映射的扭矩值。
 * @param t_max 扭矩上限。
 * @param t_min 扭矩下限。
 * @return 量化后的整数值。
 */
int read_dm_motor_tor(float tor_float, float t_max, float t_min);

/**
 * @brief 把 MIT 协议 16 bit 位置值还原为浮点数。
 * @param pos_int 协议位置整数。
 * @param p_max 位置上限。
 * @param p_min 位置下限。
 * @return 还原后的浮点位置。
 */
float set_dm_motor_pos(int pos_int, float p_max, float p_min);

/**
 * @brief 把 MIT 协议 12 bit 速度值还原为浮点数。
 * @param vel_int 协议速度整数。
 * @param v_max 速度上限。
 * @param v_min 速度下限。
 * @return 还原后的浮点速度。
 */
float set_dm_motor_vel(int vel_int, float v_max, float v_min);

/**
 * @brief 把 MIT 协议 12 bit 扭矩值还原为浮点数。
 * @param tor_int 协议扭矩整数。
 * @param t_max 扭矩上限。
 * @param t_min 扭矩下限。
 * @return 还原后的浮点扭矩。
 */
float set_dm_motor_tor(int tor_int, float t_max, float t_min);
