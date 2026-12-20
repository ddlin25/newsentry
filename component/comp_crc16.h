#pragma once

/**
 * @file comp_crc16.h
 * @brief 协议层通用 CRC16-MCRF4XX 校验工具（供 VT13 与 Vision 帧校验使用，无裁判系统依赖）
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint16_t comp_crc16_calc(const uint8_t *data, size_t len, uint16_t init);
bool comp_crc16_verify(const uint8_t *frame, size_t frame_len);
void comp_crc16_append(uint8_t *frame, size_t frame_len);

#ifdef __cplusplus
}
#endif
