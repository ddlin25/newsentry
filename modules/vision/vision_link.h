#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "bsp_usb.h"
#include "comp_cmd.h"
#include "comp_def.h"
#include "task.h"

// ==================== Vision 协议与缓冲常量 ====================

#define VISION_FRAME_HEAD_0 ((uint8_t)'S')            //! 通用帧头第 0 字节 'S' (0x53)
#define VISION_FRAME_HEAD_GIMBAL ((uint8_t)'P')       //! 云台帧第 1 字节 'P' (0x50)：TX 43B / RX 29B
#define VISION_FRAME_HEAD_NAV ((uint8_t)'N')          //! 独立导航帧第 1 字节 'N' (0x4E)：RX 13B
#define VISION_FRAME_HEAD_COMBINED ((uint8_t)'X')     //! 云台+导航合并帧第 1 字节 'X' (0x58)：RX 38B
#define VISION_FRAME_HEAD_1 VISION_FRAME_HEAD_GIMBAL  //! 兼容旧宏名：默认指向 'P'

#define VISION_TX_FRAME_SIZE (43u)                  //! 电控 -> 视觉 GimbalToVision 固定帧长（'S','P'）
#define VISION_RX_FRAME_SIZE (29u)                  //! 视觉 -> 电控 VisionToGimbal 固定帧长（'S','P'）
#define VISION_NAV_FRAME_SIZE (13u)                 //! 视觉 -> 电控 NavToChassis 固定帧长（'S','N'）
#define VISION_COMBINED_FRAME_SIZE (38u)            //! 视觉 -> 电控 VisionNavFrame 固定帧长（'S','X'）
#define VISION_RX_MAX_FRAME_SIZE VISION_COMBINED_FRAME_SIZE  //! RX 单帧最大长度

#define VISION_RX_BATCH_SIZE (128u)                 //! 单次从环形 FIFO 批量取出的最大字节数
#define VISION_RX_FIFO_SIZE (512u)                  //! ISR 到任务的环形 FIFO 长度，必须为 2 的幂
#define VISION_OFFLINE_TIMEOUT_MS (500u)            //! 超过该时间未收到合法帧则判定离线

#ifdef __cplusplus
extern "C" {
#endif

// ==================== 协议数据结构 ====================

//! 电控 -> 视觉工作模式枚举（GimbalToVision.mode）。
typedef enum {
  VISION_TX_MODE_IDLE = 0u,        //! 空闲
  VISION_TX_MODE_AUTO_AIM = 1u,    //! 自瞄
  VISION_TX_MODE_SMALL_BUFF = 2u,  //! 小符
  VISION_TX_MODE_BIG_BUFF = 3u,    //! 大符
} vision_tx_mode_e;

//! 视觉 -> 电控云台控制模式枚举（VisionToGimbal.mode / VisionNavFrame.mode）。
typedef enum {
  VISION_RX_MODE_NO_CTRL = 0u,       //! 不控制云台
  VISION_RX_MODE_CTRL_NO_FIRE = 1u,  //! 控制云台但不开火
  VISION_RX_MODE_CTRL_FIRE = 2u,     //! 控制云台并开火
} vision_rx_mode_e;

//! 视觉/导航 -> 电控底盘控制模式枚举（NavToChassis.mode / VisionNavFrame.nav_mode）。
typedef enum {
  VISION_NAV_MODE_STOP = 0u,   //! 停车（默认安全态，忽略 vx/wz 并刹停）
  VISION_NAV_MODE_MOVE = 1u,   //! 按 vx/wz 移动
  VISION_NAV_MODE_ESTOP = 2u,  //! 急停（忽略 vx/wz 并刹停）
} vision_nav_mode_e;

//! 电控 -> 视觉发送数据结构（对应 43 字节 GimbalToVision 载荷）。
typedef struct {
  uint8_t mode;           //! 工作模式，见 vision_tx_mode_e
  float q[4];             //! 云台到世界坐标系的单位四元数，顺序 w, x, y, z
  float yaw;              //! 当前云台 yaw 角（rad）
  float yaw_vel;          //! 当前云台 yaw 角速度（rad/s）
  float pitch;            //! 当前云台 pitch 角（rad）
  float pitch_vel;        //! 当前云台 pitch 角速度（rad/s）
  float bullet_speed;     //! 当前弹速（m/s）
  uint16_t bullet_count;  //! 累计发弹数
} vision_tx_data_t;

//! 视觉 -> 电控云台指令数据结构（来自 'S','P' 29B 或 'S','X' 38B 帧）。
typedef struct {
  uint8_t mode;     //! 控制模式，见 vision_rx_mode_e
  float yaw;        //! 目标 yaw 角（rad）
  float yaw_vel;    //! 目标 yaw 角速度（rad/s）
  float yaw_acc;    //! 目标 yaw 角加速度（rad/s^2）
  float pitch;      //! 目标 pitch 角（rad）
  float pitch_vel;  //! 目标 pitch 角速度（rad/s）
  float pitch_acc;  //! 目标 pitch 角加速度（rad/s^2）
} vision_rx_data_t;

//! 导航 -> 电控底盘速度指令数据结构（来自 'S','N' 13B 或 'S','X' 38B 帧）。
typedef struct {
  uint8_t mode;  //! 底盘模式，见 vision_nav_mode_e（0 停车 / 1 按 vx,wz 走 / 2 急停）
  float vx;      //! 前进速度（m/s，正=前进）
  float wz;      //! 转向角速度（rad/s，正=左转，右手系绕 z）
} vision_nav_data_t;

//! 视觉 USB CDC 收发诊断统计。
typedef struct {
  uint32_t rx_ok_count;           //! 接收并校验通过的有效帧总数（SP + SN + SX）
  uint32_t rx_gimbal_ok_count;    //! 收到的有效 'S','P' 云台帧数
  uint32_t rx_nav_ok_count;       //! 收到的有效 'S','N' 导航帧数
  uint32_t rx_combined_ok_count;  //! 收到的有效 'S','X' 合并帧数
  uint32_t rx_crc_err_count;      //! 帧头匹配但 CRC16 校验失败的次数
  uint32_t rx_invalid_count;      //! CRC 通过但模式或浮点值非法的次数
  uint32_t rx_overflow_count;     //! ISR -> 任务软件 FIFO 溢出丢弃的字节数
  uint32_t tx_ok_count;           //! 成功提交到 USB CDC IN 的帧数
  uint32_t tx_err_count;          //! USB CDC TX 提交失败的次数
} vision_stats_t;

//! 供云台任务读取的视觉指令只读快照。
typedef struct {
  vision_rx_data_t data;  //! 最新有效云台控制指令；离线时清零
  bool online;            //! 云台通道是否在线（收到过 'S','P' 或 'S','X' 且未超 500 ms）
  uint32_t last_rx_ms;    //! 最近一帧合法云台帧的 HAL_GetTick() 时间戳
  vision_stats_t stats;   //! 收发统计快照
} vision_snapshot_t;

//! 供底盘任务读取的导航指令只读快照。
typedef struct {
  vision_nav_data_t data;  //! 最新有效底盘指令；离线或 mode!=MOVE 时 vx/wz 清零
  bool online;             //! 导航通道是否在线（收到过 'S','N' 或 'S','X' 且未超 500 ms）
  uint32_t last_rx_ms;     //! 最近一帧合法导航帧的 HAL_GetTick() 时间戳
  vision_stats_t stats;    //! 收发统计快照
} vision_nav_snapshot_t;

//! 视觉与导航共用 USB_OTG_FS CDC 通信对象。
//! TX 发送 43 字节 'S','P' 姿态帧；RX 同时兼容解析 'S','P'(29B)、'S','N'(13B)、'S','X'(38B) 三类帧。
typedef struct {
  TaskHandle_t thread_alert;                    //! 接收事件通知的 FreeRTOS 任务句柄
  vision_rx_data_t rx_data;                     //! 最近一次合法解析的云台控制指令
  vision_nav_data_t nav_data;                   //! 最近一次合法解析的底盘导航指令
  bool online_;                                 //! 云台指令通道是否在线
  bool has_valid_rx_;                           //! 启动后是否至少收到过一帧合法云台指令
  bool nav_online_;                             //! 底盘导航通道是否在线
  bool has_valid_nav_rx_;                       //! 启动后是否至少收到过一帧合法导航指令
  bool started_;                                //! 协议收发状态机是否已启动
  bool usb_was_configured_;                     //! 上一次周期记录的 USB 枚举状态，用于断连复位解析器
  uint32_t last_rx_ms_;                         //! 最近一帧合法云台指令时间戳（ms）
  uint32_t last_nav_rx_ms_;                     //! 最近一帧合法导航指令时间戳（ms）
  STM32USB_t usb_;                              //! USB_OTG_FS CDC 底层驱动控制块
  err_t init_error_;                            //! USB BSP 初始化结果
  uint8_t rx_stash_[VISION_RX_MAX_FRAME_SIZE];  //! 跨回调半包暂存缓冲（最多保留 <38 字节）
  uint16_t rx_stash_len_;                       //! 当前半包暂存有效字节数
  vision_stats_t stats_;                        //! 内部收发统计
} Vision_t;

// ==================== 公有接口 ====================

//! 初始化 Vision 对象并绑定 USB_OTG_FS CDC 句柄与接收回调。
err_t Vision_Init(Vision_t *self, USBD_HandleTypeDef *usb_handle);
//! 启动视觉协议收发状态机（可在 USB 主机尚未枚举时调用）。
err_t Vision_Start(Vision_t *self);
//! 查询 USB_OTG_FS CDC 是否已由上位机枚举就绪。
bool Vision_IsUsbConnected(const Vision_t *self);
//! 任务周期入口：等待 RX 通知、排空 FIFO、自动分流解包 SP/SN/SX 帧并维护离线状态。
void Vision_Update(Vision_t *self, uint32_t timeout_ms);
//! 按小端 packed 格式打包并经 USB CDC 发送 43 字节 GimbalToVision 帧（'S','P'）。
err_t Vision_Send(Vision_t *self, const vision_tx_data_t *tx_data);
//! 临界区安全读取最新云台视觉指令快照（兼容 'S','P' 与 'S','X'）；返回云台通道是否在线。
bool Vision_GetSnapshot(const Vision_t *self, vision_snapshot_t *out);
//! 临界区安全读取最新底盘导航指令快照（兼容 'S','N' 与 'S','X'）；返回导航通道是否在线。
bool Vision_GetNavSnapshot(const Vision_t *self, vision_nav_snapshot_t *out);
//! 将 ZYX 欧拉角（rad）转换为单位四元数（w, x, y, z）。
void Vision_EulerRadToQuat(float roll_rad, float pitch_rad, float yaw_rad,
                           float q_out[4]);
//! 从单位四元数（w, x, y, z）反解 ZYX 欧拉角 yaw 与 pitch（rad）。
void Vision_QuatToYawPitchRad(const float q[4], float *yaw_rad,
                              float *pitch_rad);

#ifdef __cplusplus
}
#endif
