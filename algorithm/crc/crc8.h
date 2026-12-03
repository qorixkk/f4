/**
 ******************************************************************************
 * @file    crc8.h
 * @brief   8 位循环冗余校验（CRC-8）算法头文件
 * @note    采用 MSB-first 查表法实现，生成多项式为 0x31（x^8 + x^5 + x^4 + 1），
 *          初始值为 0x00，无输入/输出反转，无结果异或（SHT75 查表参数）。
 ******************************************************************************
 */
#ifndef __CRC8_H
#define __CRC8_H

#include "main.h"

/** @brief CRC-8 校验初始值 */
#define CRC_START_8 0x00

/**
 * @brief  计算一段字节数据的 8 位 CRC 校验值
 * @param  input_str 待校验数据缓冲区首地址（为 NULL 时直接返回初始值 CRC_START_8）
 * @param  num_bytes 待校验数据长度（字节数）
 * @return uint8_t   计算得到的 8 位 CRC 校验值
 */
uint8_t crc_8(const uint8_t *input_str, uint16_t num_bytes);

/**
 * @brief  流式增量更新 8 位 CRC 校验值（逐字节计算）
 * @param  crc 上一字节计算后的 CRC 值（首字节传入 CRC_START_8）
 * @param  val 当前参与校验的新字节数据
 * @return uint8_t 更新后的 8 位 CRC 校验值
 */
uint8_t update_crc_8(uint8_t crc, uint8_t val);

#endif
