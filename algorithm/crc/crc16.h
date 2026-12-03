/**
 ******************************************************************************
 * @file    crc16.h
 * @brief   16 位循环冗余校验（CRC-16 / Modbus）算法头文件
 * @note    采用 LSB-first 动态查表法实现，反转生成多项式为 0xA001（对应正常多项式
 *          0x8005，即 x^16 + x^15 + x^2 + 1），初始值为 0xFFFF，符合 CRC-16/MODBUS 规范。
 ******************************************************************************
 */
#ifndef __CRC16_H
#define __CRC16_H
#include "main.h"

/** @brief CRC-16 校验初始值（本工程中与 Modbus 初始值一致，均为 0xFFFF） */
#define CRC_START_16 0xFFFF
/** @brief CRC-16/MODBUS 校验初始值 */
#define CRC_START_MODBUS 0xFFFF
/** @brief CRC-16 反转生成多项式（0x8005 按位反转后得到 0xA001，适用于右移算法） */
#define CRC_POLY_16 0xA001

/**
 * @brief  计算一段字节数据的 16 位 CRC 校验值（初始值 CRC_START_16）
 * @param  input_str 待校验数据缓冲区首地址（为 NULL 时返回初始值）
 * @param  num_bytes 待校验数据长度（字节数）
 * @return uint16_t  16 位 CRC 校验值
 */
uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes);

/**
 * @brief  计算一段字节数据的 16 位 Modbus CRC 校验值（初始值 CRC_START_MODBUS）
 * @param  input_str 待校验数据缓冲区首地址（为 NULL 时返回初始值）
 * @param  num_bytes 待校验数据长度（字节数）
 * @return uint16_t  16 位 Modbus CRC 校验值
 */
uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes);

/**
 * @brief  流式增量更新 16 位 CRC 校验值（逐字节计算）
 * @param  crc 上一字节计算后的 CRC 值（首字节传入 CRC_START_16 或 CRC_START_MODBUS）
 * @param  c   当前参与校验的新字节数据
 * @return uint16_t 更新后的 16 位 CRC 校验值
 */
uint16_t update_crc_16(uint16_t crc, uint8_t c);

/**
 * @brief  初始化 256 项 CRC-16 查表数组（crc_tab16）
 * @note   各校验函数在首次调用时会自动懒加载调用本函数；
 *         若在多任务/中断并发环境下使用，建议在系统初始化阶段显式调用一次。
 */
void init_crc16_tab(void);

#endif
