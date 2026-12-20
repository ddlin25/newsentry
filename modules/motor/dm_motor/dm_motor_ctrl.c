/**
 * @file dm_motor_ctrl.c
 * @brief 达妙电机对象初始化、CAN 反馈分发和参数轮询状态机实现。
 *
 * 本文件维护六个全局电机对象，并通过 bsp_can 的订阅式接收接口处理标准数据帧。
 * CAN 回调运行在接收中断上下文：实时反馈直接解析，寄存器反馈只保存为每电机一份
 * 快照；任务上下文随后消费快照并推进参数读取状态机。
 *
 * @note 参数快照是“最新一帧覆盖旧帧”的单槽结构，不是消息队列。若任务消费速度
 *       低于参数反馈到达速度，中间反馈可能被后到帧覆盖。
 */
#include "dm_motor_ctrl.h"

#include "comp_utils.h"
#include "convert.h"
#include "dm_motor_drv.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/** @brief 六个预定义电机对象，索引由 motor_num 枚举给出。 */
motor_t motor[num];

/**
 * @brief 单个电机的寄存器反馈快照。
 *
 * data 保存完整 8 字节 CAN 数据区；pending 在中断写入新快照后置位，在任务上下文
 * 成功取走快照后清零。
 */
typedef struct {
  uint8_t data[BSP_CAN_DATA_SIZE]; ///< 最近一帧寄存器反馈数据
  volatile bool pending;           ///< true 表示存在尚未消费的新快照
} dm_motor_param_snapshot_t;

/** @brief 与全局 motor 数组一一对应的寄存器反馈快照。 */
static dm_motor_param_snapshot_t dm_motor_param_snapshots[num];

/** @brief 与全局 motor 数组一一对应的 CAN 总线绑定表（NULL 表示未注册）。 */
static STM32CAN_t *dm_motor_buses[num];

static void dm_motor_rx_callback(STM32CAN_t *hcan,
                                 const BSP_CAN_Frame_t *frame,
                                 void *context);

/**
 * @brief 在 CAN 回调中保存指定电机的最新寄存器反馈。
 * @param motor_index 全局 motor 数组中的电机索引。
 * @param rx_data 长度为 BSP_CAN_DATA_SIZE 的接收数据区。
 *
 * 本函数在接收中断上下文执行。先复制完整数据，再置 pending，确保任务侧看到
 * pending=true 时快照内容已经更新。
 */
static void dm_motor_store_param_snapshot(motor_num motor_index,
                                          const uint8_t *rx_data) {
  memcpy(dm_motor_param_snapshots[motor_index].data, rx_data,
         BSP_CAN_DATA_SIZE);
  __asm__ volatile("" ::: "memory");
  dm_motor_param_snapshots[motor_index].pending = true;
}

/**
 * @brief 在任务上下文原子地取出一个寄存器反馈快照。
 * @param target 必须指向全局 motor 数组中的某个电机对象。
 * @param rx_data 接收快照的 BSP_CAN_DATA_SIZE 字节缓冲区。
 * @return 有待处理快照时返回 true，否则返回 false。
 *
 * 函数先把对象指针转换为数组索引，再短暂关闭中断，完成“检查 pending、复制数据、
 * 清除 pending”的不可分割操作。恢复时写回进入临界区前的 PRIMASK，因此不会错误
 * 打开调用前已经关闭的中断。
 */
static bool dm_motor_take_param_snapshot(motor_t *target, uint8_t *rx_data) {
  motor_num motor_index;
  for (motor_index = Motor1; motor_index < num;
       motor_index = (motor_num)(motor_index + 1)) {
    if (target == &motor[motor_index]) {
      break;
    }
  }
  if (motor_index == num) {
    return false;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool pending = dm_motor_param_snapshots[motor_index].pending;
  if (pending) {
    memcpy(rx_data, dm_motor_param_snapshots[motor_index].data,
           BSP_CAN_DATA_SIZE);
    dm_motor_param_snapshots[motor_index].pending = false;
  }
  __set_PRIMASK(primask);
  return pending;
}

static uint8_t dm_motor_expected_rid(uint8_t read_flag) {
  if ((read_flag >= 1U) && (read_flag <= 37U)) {
    return (uint8_t)(read_flag - 1U);
  }
  if ((read_flag >= 38U) && (read_flag <= 43U)) {
    return (uint8_t)(read_flag + 12U);
  }
  if ((read_flag >= 44U) && (read_flag <= 45U)) {
    return (uint8_t)(read_flag + 36U);
  }
  return 0xFFU;
}

/**
 * @brief 把一帧反馈分发给指定电机对象。
 * @param motor_index 目标电机在全局数组中的索引。
 * @param rx_data 长度为 BSP_CAN_DATA_SIZE 的接收数据区。
 *
 * 仅在 read_flag 非 0 且 byte0/1 匹配电机 CAN ID、byte2 == 0x33、byte3 匹配期望
 * RID 时才视为寄存器读取响应帧并存入参数快照，避免把正常实时反馈误判为参数帧。
 */
static void dm_motor_dispatch_feedback(motor_num motor_index,
                                       const uint8_t *rx_data) {
  ASSERT(motor_index < num);
  ASSERT(rx_data != NULL);

  if ((motor_index >= num) || (rx_data == NULL)) {
    return;
  }

  motor_t *target = &motor[motor_index];
  const uint8_t expected_id_l = (uint8_t)(target->id & 0xFFU);
  const uint8_t expected_id_h = (uint8_t)((target->id >> 8U) & 0x07U);
  const uint8_t expected_rid = dm_motor_expected_rid(target->tmp.read_flag);
  if ((expected_rid != 0xFFU) && (rx_data[2] == 0x33U) &&
      (rx_data[0] == expected_id_l) && (rx_data[1] == expected_id_h) &&
      (rx_data[3] == expected_rid)) {
    dm_motor_store_param_snapshot(motor_index, rx_data);
    return;
  }

  dm_motor_fbdata(target, rx_data);
  target->last_feedback_tick = HAL_GetTick();
  target->has_feedback = true;
}

static uint16_t dm_motor_mode_offset(mode_e mode) {
  switch (mode) {
  case mit_mode:
    return MIT_MODE;
  case pos_mode:
    return POS_MODE;
  case spd_mode:
    return SPD_MODE;
  case psi_mode:
    return PSI_MODE;
  default:
    return 0xFFFFU;
  }
}

/**
 * @brief 清空六个电机对象、总线绑定表和参数快照（不预填默认 ID，不占 CAN RX 槽）。
 */
void dm_motor_init(void) {
  memset(motor, 0, sizeof(motor));
  memset(dm_motor_param_snapshots, 0, sizeof(dm_motor_param_snapshots));
  memset(dm_motor_buses, 0, sizeof(dm_motor_buses));
}

err_t dm_motor_register(STM32CAN_t *can, const dm_motor_config_t *cfg,
                        motor_t **out_motor) {
  if ((can == NULL) || (cfg == NULL)) {
    return PTR_NULL;
  }
  if (can->started_) {
    return STATE_ERR;
  }
  if ((cfg->index < Motor1) || (cfg->index >= num)) {
    return ARG_ERR;
  }
  if (dm_motor_buses[cfg->index] != NULL) {
    return STATE_ERR;
  }

  const uint16_t mode_offset = dm_motor_mode_offset(cfg->mode);
  if ((mode_offset == 0xFFFFU) || (cfg->id == 0U) || (cfg->mst_id == 0U) ||
      (cfg->id > 0x7FFU) || (cfg->mst_id > 0x7FFU) ||
      ((uint32_t)cfg->id + (uint32_t)mode_offset > 0x7FFU) ||
      (cfg->id == cfg->mst_id) ||
      !isfinite(cfg->pmax) || (cfg->pmax <= 0.0f) ||
      !isfinite(cfg->vmax) || (cfg->vmax <= 0.0f) ||
      !isfinite(cfg->tmax) || (cfg->tmax <= 0.0f)) {
    return ARG_ERR;
  }

  /* 同总线防重：命令 ID 与反馈 ID 均不得与同 CAN 上已注册达妙电机冲突。 */
  for (motor_num i = Motor1; i < num; i = (motor_num)(i + 1)) {
    if (dm_motor_buses[i] != can) {
      continue;
    }
    if ((motor[i].id == cfg->id) || (motor[i].mst_id == cfg->mst_id) ||
        (motor[i].id == cfg->mst_id) || (motor[i].mst_id == cfg->id)) {
      return ARG_ERR;
    }
  }

  /* 先确保 RX 回调订阅成功（幂等），再写入表项，避免失败时残留半注册状态。 */
  const err_t sub_res = STM32CAN_SubscribeRx(can, dm_motor_rx_callback, NULL);
  if (sub_res != OK) {
    return sub_res;
  }

  motor_t *slot = &motor[cfg->index];
  memset(slot, 0, sizeof(*slot));
  memset(&dm_motor_param_snapshots[cfg->index], 0,
         sizeof(dm_motor_param_snapshots[cfg->index]));
  slot->id = cfg->id;
  slot->mst_id = cfg->mst_id;
  slot->tmp.read_flag = 1U;
  slot->ctrl.mode = (uint8_t)cfg->mode;
  slot->tmp.PMAX = cfg->pmax;
  slot->tmp.VMAX = cfg->vmax;
  slot->tmp.TMAX = cfg->tmax;
  dm_motor_buses[cfg->index] = can;

  if (out_motor != NULL) {
    *out_motor = slot;
  }
  return OK;
}

/**
 * @brief 消费参数反馈并推进完整寄存器轮询。
 * @param hcan 已初始化的 BSP CAN 设备。
 * @param motor 待读取参数的全局电机对象。
 *
 * 每次调用先尝试原子取出该电机的最新参数快照；若存在，则由 receive_motor_data()
 * 写入寄存器镜像并推进 read_flag。随后根据新的 read_flag 发送下一项读取命令：
 * - 状态 1～37 对应寄存器 0～36；
 * - 状态 38～43 对应寄存器 50～55；
 * - 状态 44～45 对应寄存器 80～81；
 * - 状态 0 表示轮询完成，不再发送。
 *
 * 未收到反馈时 read_flag 保持不变，因此周期调用会重发当前寄存器请求。调用周期即
 * 重试间隔，应由任务调度控制，避免在高速循环中持续占用 CAN 总线。
 */
void read_all_motor_data(STM32CAN_t *hcan, motor_t *motor) {
  uint8_t rx_data[BSP_CAN_DATA_SIZE];
  if (dm_motor_take_param_snapshot(motor, rx_data)) {
    receive_motor_data(motor, rx_data);
  }

  switch (motor->tmp.read_flag) {
  case 1:
    read_motor_data(hcan, motor->id, 0);
    break; // UV_Value
  case 2:
    read_motor_data(hcan, motor->id, 1);
    break; // KT_Value
  case 3:
    read_motor_data(hcan, motor->id, 2);
    break; // OT_Value
  case 4:
    read_motor_data(hcan, motor->id, 3);
    break; // OC_Value
  case 5:
    read_motor_data(hcan, motor->id, 4);
    break; // ACC
  case 6:
    read_motor_data(hcan, motor->id, 5);
    break; // DEC
  case 7:
    read_motor_data(hcan, motor->id, 6);
    break; // MAX_SPD
  case 8:
    read_motor_data(hcan, motor->id, 7);
    break; // MST_ID
  case 9:
    read_motor_data(hcan, motor->id, 8);
    break; // ESC_ID
  case 10:
    read_motor_data(hcan, motor->id, 9);
    break; // TIMEOUT
  case 11:
    read_motor_data(hcan, motor->id, 10);
    break; // CTRL_MODE
  case 12:
    read_motor_data(hcan, motor->id, 11);
    break; // Damp
  case 13:
    read_motor_data(hcan, motor->id, 12);
    break; // Inertia
  case 14:
    read_motor_data(hcan, motor->id, 13);
    break; // Rsv1
  case 15:
    read_motor_data(hcan, motor->id, 14);
    break; // sw_ver
  case 16:
    read_motor_data(hcan, motor->id, 15);
    break; // Rsv2
  case 17:
    read_motor_data(hcan, motor->id, 16);
    break; // NPP
  case 18:
    read_motor_data(hcan, motor->id, 17);
    break; // Rs
  case 19:
    read_motor_data(hcan, motor->id, 18);
    break; // Ls
  case 20:
    read_motor_data(hcan, motor->id, 19);
    break; // Flux
  case 21:
    read_motor_data(hcan, motor->id, 20);
    break; // Gr
  case 22:
    read_motor_data(hcan, motor->id, 21);
    break; // PMAX
  case 23:
    read_motor_data(hcan, motor->id, 22);
    break; // VMAX
  case 24:
    read_motor_data(hcan, motor->id, 23);
    break; // TMAX
  case 25:
    read_motor_data(hcan, motor->id, 24);
    break; // I_BW
  case 26:
    read_motor_data(hcan, motor->id, 25);
    break; // KP_ASR
  case 27:
    read_motor_data(hcan, motor->id, 26);
    break; // KI_ASR
  case 28:
    read_motor_data(hcan, motor->id, 27);
    break; // KP_APR
  case 29:
    read_motor_data(hcan, motor->id, 28);
    break; // KI_APR
  case 30:
    read_motor_data(hcan, motor->id, 29);
    break; // OV_Value
  case 31:
    read_motor_data(hcan, motor->id, 30);
    break; // GREF
  case 32:
    read_motor_data(hcan, motor->id, 31);
    break; // Deta
  case 33:
    read_motor_data(hcan, motor->id, 32);
    break; // V_BW
  case 34:
    read_motor_data(hcan, motor->id, 33);
    break; // IQ_cl
  case 35:
    read_motor_data(hcan, motor->id, 34);
    break; // VL_cl
  case 36:
    read_motor_data(hcan, motor->id, 35);
    break; // can_br
  case 37:
    read_motor_data(hcan, motor->id, 36);
    break; // sub_ver
  case 38:
    read_motor_data(hcan, motor->id, 50);
    break; // u_off
  case 39:
    read_motor_data(hcan, motor->id, 51);
    break; // v_off
  case 40:
    read_motor_data(hcan, motor->id, 52);
    break; // k1
  case 41:
    read_motor_data(hcan, motor->id, 53);
    break; // k2
  case 42:
    read_motor_data(hcan, motor->id, 54);
    break; // m_off
  case 43:
    read_motor_data(hcan, motor->id, 55);
    break; // dir
  case 44:
    read_motor_data(hcan, motor->id, 80);
    break; // p_m
  case 45:
    read_motor_data(hcan, motor->id, 81);
    break; // x_out
  }
}

/**
 * @brief 解析寄存器反馈，更新参数镜像并推进读取状态。
 * @param motor 接收参数结果的电机对象。
 * @param data 长度为 BSP_CAN_DATA_SIZE 的寄存器反馈数据区。
 *
 * 仅在 read_flag 非 0 且 byte2 为读取命令字 0x33 时处理数据。byte3 是寄存器编号，
 * byte4～7 按小端顺序重解释为 float 或 uint32_t：
 * - ID、超时、模式、版本、极对数和波特率等离散字段使用 uint32_t；
 * - 阈值、环路参数、映射范围和校准量等连续字段使用 float。
 *
 * 每个已知寄存器处理完成后，把 read_flag 设置为下一轮询状态；寄存器 81 完成后
 * 清零 read_flag。未知寄存器编号不会修改参数，也不会推进状态。
 */
void receive_motor_data(motor_t *motor, const uint8_t *data) {
  if ((motor == NULL) || (data == NULL) || (motor->tmp.read_flag == 0U))
    return;

  const uint8_t expected_rid = dm_motor_expected_rid(motor->tmp.read_flag);
  if ((expected_rid == 0xFFU) || (data[3] != expected_rid)) {
    return;
  }

  float_type_u y;

  if (data[2] == 0x33) {
    y.b_val[0] = data[4];
    y.b_val[1] = data[5];
    y.b_val[2] = data[6];
    y.b_val[3] = data[7];

    switch (data[3]) {
    case 0:
      motor->tmp.UV_Value = y.f_val;
      motor->tmp.read_flag = 2;
      break;
    case 1:
      motor->tmp.KT_Value = y.f_val;
      motor->tmp.read_flag = 3;
      break;
    case 2:
      motor->tmp.OT_Value = y.f_val;
      motor->tmp.read_flag = 4;
      break;
    case 3:
      motor->tmp.OC_Value = y.f_val;
      motor->tmp.read_flag = 5;
      break;
    case 4:
      motor->tmp.ACC = y.f_val;
      motor->tmp.read_flag = 6;
      break;
    case 5:
      motor->tmp.DEC = y.f_val;
      motor->tmp.read_flag = 7;
      break;
    case 6:
      motor->tmp.MAX_SPD = y.f_val;
      motor->tmp.read_flag = 8;
      break;
    case 7:
      motor->tmp.MST_ID = y.u_val;
      motor->tmp.read_flag = 9;
      break;
    case 8:
      motor->tmp.ESC_ID = y.u_val;
      motor->tmp.read_flag = 10;
      break;
    case 9:
      motor->tmp.TIMEOUT = y.u_val;
      motor->tmp.read_flag = 11;
      break;
    case 10:
      motor->tmp.cmode = y.u_val;
      motor->tmp.read_flag = 12;
      break;
    case 11:
      motor->tmp.Damp = y.f_val;
      motor->tmp.read_flag = 13;
      break;
    case 12:
      motor->tmp.Inertia = y.f_val;
      motor->tmp.read_flag = 14;
      break;
    case 13:
      motor->tmp.hw_ver = y.u_val;
      motor->tmp.read_flag = 15;
      break;
    case 14:
      motor->tmp.sw_ver = y.u_val;
      motor->tmp.read_flag = 16;
      break;
    case 15:
      motor->tmp.SN = y.u_val;
      motor->tmp.read_flag = 17;
      break;
    case 16:
      motor->tmp.NPP = y.u_val;
      motor->tmp.read_flag = 18;
      break;
    case 17:
      motor->tmp.Rs = y.f_val;
      motor->tmp.read_flag = 19;
      break;
    case 18:
      motor->tmp.Ls = y.f_val;
      motor->tmp.read_flag = 20;
      break;
    case 19:
      motor->tmp.Flux = y.f_val;
      motor->tmp.read_flag = 21;
      break;
    case 20:
      motor->tmp.Gr = y.f_val;
      motor->tmp.read_flag = 22;
      break;
    case 21:
      motor->tmp.PMAX = y.f_val;
      motor->tmp.read_flag = 23;
      break;
    case 22:
      motor->tmp.VMAX = y.f_val;
      motor->tmp.read_flag = 24;
      break;
    case 23:
      motor->tmp.TMAX = y.f_val;
      motor->tmp.read_flag = 25;
      break;
    case 24:
      motor->tmp.I_BW = y.f_val;
      motor->tmp.read_flag = 26;
      break;
    case 25:
      motor->tmp.KP_ASR = y.f_val;
      motor->tmp.read_flag = 27;
      break;
    case 26:
      motor->tmp.KI_ASR = y.f_val;
      motor->tmp.read_flag = 28;
      break;
    case 27:
      motor->tmp.KP_APR = y.f_val;
      motor->tmp.read_flag = 29;
      break;
    case 28:
      motor->tmp.KI_APR = y.f_val;
      motor->tmp.read_flag = 30;
      break;
    case 29:
      motor->tmp.OV_Value = y.f_val;
      motor->tmp.read_flag = 31;
      break;
    case 30:
      motor->tmp.GREF = y.f_val;
      motor->tmp.read_flag = 32;
      break;
    case 31:
      motor->tmp.Deta = y.f_val;
      motor->tmp.read_flag = 33;
      break;
    case 32:
      motor->tmp.V_BW = y.f_val;
      motor->tmp.read_flag = 34;
      break;
    case 33:
      motor->tmp.IQ_cl = y.f_val;
      motor->tmp.read_flag = 35;
      break;
    case 34:
      motor->tmp.VL_cl = y.f_val;
      motor->tmp.read_flag = 36;
      break;
    case 35:
      motor->tmp.can_br = y.u_val;
      motor->tmp.read_flag = 37;
      break;
    case 36:
      motor->tmp.sub_ver = y.u_val;
      motor->tmp.read_flag = 38;
      break;
    case 50:
      motor->tmp.u_off = y.f_val;
      motor->tmp.read_flag = 39;
      break;
    case 51:
      motor->tmp.v_off = y.f_val;
      motor->tmp.read_flag = 40;
      break;
    case 52:
      motor->tmp.k1 = y.f_val;
      motor->tmp.read_flag = 41;
      break;
    case 53:
      motor->tmp.k2 = y.f_val;
      motor->tmp.read_flag = 42;
      break;
    case 54:
      motor->tmp.m_off = y.f_val;
      motor->tmp.read_flag = 43;
      break;
    case 55:
      motor->tmp.dir = y.f_val;
      motor->tmp.read_flag = 44;
      break;
    case 80:
      motor->tmp.p_m = y.f_val;
      motor->tmp.read_flag = 45;
      break;
    case 81:
      motor->tmp.x_out = y.f_val;
      motor->tmp.read_flag = 0;
      break;
    }
  }
}

/**
************************************************************************
* @brief:      	read_dm_motor_pos:
*将电机位置浮点数转换为无符号整数（编码器格式）
* @param:      	pos_float: 位置浮点数值（单位：rad）
* @param:      	p_max: 位置最大值（单位：rad）
* @param:      	p_min: 位置最小值（单位：rad）
* @retval:     	16位无符号整数编码的位置值
* @details:    	用于将控制命令中的位置设定值转换为CAN通信所需的整数格式。
*               采用16位编码，可表示65536个位置离散值。
************************************************************************
**/
int read_dm_motor_pos(float pos_float, float p_max, float p_min) {
  return float_to_uint(pos_float, p_min, p_max, 16);
}

/**
************************************************************************
* @brief:      	read_dm_motor_vel: 将电机速度浮点数转换为无符号整数
* @param:      	vel_float: 速度浮点数值（单位：rad/s）
* @param:      	v_max: 速度最大值（单位：rad/s）
* @param:      	v_min: 速度最小值（单位：rad/s）
* @retval:     	12位无符号整数编码的速度值
* @details:    	用于将控制命令中的速度设定值转换为CAN通信所需的整数格式。
*               采用12位编码，可表示4096个速度离散值。
************************************************************************
**/
int read_dm_motor_vel(float vel_float, float v_max, float v_min) {
  return float_to_uint(vel_float, v_min, v_max, 12);
}

/**
************************************************************************
* @brief:      	read_dm_motor_tor: 将电机扭矩浮点数转换为无符号整数
* @param:      	tor_float: 扭矩浮点数值（单位：N·m）
* @param:      	t_max: 扭矩最大值（单位：N·m）
* @param:      	t_min: 扭矩最小值（单位：N·m）
* @retval:     	12位无符号整数编码的扭矩值
* @details:    	用于将控制命令中的扭矩设定值转换为CAN通信所需的整数格式。
*               采用12位编码，可表示4096个扭矩离散值。
************************************************************************
**/
int read_dm_motor_tor(float tor_float, float t_max, float t_min) {
  return float_to_uint(tor_float, t_min, t_max, 12);
}

/**
************************************************************************
* @brief:      	set_dm_motor_pos: 将无符号整数位置值转换为浮点数
* @param:      	pos_int: 16位无符号整数编码的位置值
* @param:      	p_max: 位置最大值（单位：rad）
* @param:      	p_min: 位置最小值（单位：rad）
* @retval:     	位置浮点数值（单位：rad）
* @details:    	用于解析电机反馈的位置数据，将CAN通信接收的整数格式
*               转换为实际物理量。采用16位解码。
************************************************************************
**/
float set_dm_motor_pos(int pos_int, float p_max, float p_min) {
  return uint_to_float(pos_int, p_min, p_max, 16);
}

/**
************************************************************************
* @brief:      	set_dm_motor_vel: 将无符号整数速度值转换为浮点数
* @param:      	vel_int: 12位无符号整数编码的速度值
* @param:      	v_max: 速度最大值（单位：rad/s）
* @param:      	v_min: 速度最小值（单位：rad/s）
* @retval:     	速度浮点数值（单位：rad/s）
* @details:    	用于解析电机反馈的速度数据，将CAN通信接收的整数格式
*               转换为实际物理量。采用12位解码。
************************************************************************
**/
float set_dm_motor_vel(int vel_int, float v_max, float v_min) {
  return uint_to_float(vel_int, v_min, v_max, 12);
}

/**
************************************************************************
* @brief:      	set_dm_motor_tor: 将无符号整数扭矩值转换为浮点数
* @param:      	tor_int: 12位无符号整数编码的扭矩值
* @param:      	t_max: 扭矩最大值（单位：N·m）
* @param:      	t_min: 扭矩最小值（单位：N·m）
* @retval:     	扭矩浮点数值（单位：N·m）
* @details:    	用于解析电机反馈的扭矩数据，将CAN通信接收的整数格式
*               转换为实际物理量。采用12位解码。
************************************************************************
**/
float set_dm_motor_tor(int tor_int, float t_max, float t_min) {
  return uint_to_float(tor_int, t_min, t_max, 12);
}

/**
 * @brief BSP CAN 接收订阅回调，按 dm_motor_register() 绑定的总线与 mst_id 路由反馈帧。
 *
 * 只接受 11 bit 标准数据帧且 DLC 必须为 8；未注册槽位（dm_motor_buses[i] == NULL）跳过。
 */
static void dm_motor_rx_callback(STM32CAN_t *hcan,
                                 const BSP_CAN_Frame_t *frame,
                                 void *context) {
  (void)context;

  ASSERT(hcan != NULL);
  ASSERT(frame != NULL);
  if ((hcan == NULL) || (frame == NULL) ||
      (frame->ide_ != CAN_ID_STD) ||
      (frame->rtr_ != CAN_RTR_DATA) ||
      (frame->size_ != BSP_CAN_DATA_SIZE)) {
    return;
  }

  for (motor_num index = Motor1; index < num;
       index = (motor_num)(index + 1)) {
    if ((dm_motor_buses[index] == hcan) &&
        (motor[index].mst_id != 0U) &&
        (frame->id_ == motor[index].mst_id)) {
      dm_motor_dispatch_feedback(index, frame->data_);
      break;
    }
  }
}

err_t dm_motor_attach_can(STM32CAN_t *can) {
  if (can == NULL) {
    return PTR_NULL;
  }
  return STM32CAN_SubscribeRx(can, dm_motor_rx_callback, NULL);
}

err_t dm_motor_attach_can2(STM32CAN_t *can) {
  return dm_motor_attach_can(can);
}

bool dm_motor_get_feedback(const motor_t *target, motor_fbpara_t *para_out,
                           uint32_t *tick_out) {
  if (target == NULL) {
    return false;
  }
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool has_fb = target->has_feedback;
  if (para_out != NULL) {
    *para_out = target->para;
  }
  if (tick_out != NULL) {
    *tick_out = target->last_feedback_tick;
  }
  __set_PRIMASK(primask);
  return has_fb;
}
