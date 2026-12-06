/**
 * @file crc16.hpp
 * @brief 16 位循环冗余校验（CRC-16 / Modbus）算法（纯 C++20）
 * @note  采用 LSB-first 编译期查表法实现，反转生成多项式为 0xA001（对应正常多项式
 *        0x8005，即 x^16 + x^15 + x^2 + 1），初始值为 0xFFFF，符合 CRC-16/MODBUS 规范。
 */

#pragma once

#include <cstdint>

namespace alg::crc {

/** @brief CRC-16 校验初始值（本工程中与 Modbus 初始值一致，均为 0xFFFF） */
inline constexpr uint16_t kStart16 = 0xFFFF;
/** @brief CRC-16/MODBUS 校验初始值 */
inline constexpr uint16_t kStartModbus = 0xFFFF;
/** @brief CRC-16 反转生成多项式（0x8005 按位反转后得到 0xA001，适用于右移算法） */
inline constexpr uint16_t kPoly16 = 0xA001;

/**
 * @brief  计算一段字节数据的 16 位 CRC 校验值（初始值 kStart16）
 * @param  input_str 待校验数据缓冲区首地址（为 nullptr 时返回初始值）
 * @param  num_bytes 待校验数据长度（字节数）
 * @return 16 位 CRC 校验值
 */
uint16_t crc16(const uint8_t *input_str, uint16_t num_bytes);

/**
 * @brief  计算一段字节数据的 16 位 Modbus CRC 校验值（初始值 kStartModbus）
 * @param  input_str 待校验数据缓冲区首地址（为 nullptr 时返回初始值）
 * @param  num_bytes 待校验数据长度（字节数）
 * @return 16 位 Modbus CRC 校验值
 */
uint16_t crcModbus(const uint8_t *input_str, uint16_t num_bytes);

/**
 * @brief  流式增量更新 16 位 CRC 校验值（逐字节计算）
 * @param  crc 上一字节计算后的 CRC 值（首字节传入 kStart16 或 kStartModbus）
 * @param  c   当前参与校验的新字节数据
 * @return 更新后的 16 位 CRC 校验值
 */
uint16_t updateCrc16(uint16_t crc, uint8_t c);

/**
 * @brief  查表初始化接口（C++20 查表已于编译期生成，此函数为空操作，仅保留语义兼容）
 */
void initCrc16Tab();

} // namespace alg::crc
