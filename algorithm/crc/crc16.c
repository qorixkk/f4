/**
 ******************************************************************************
 * @file    crc16.c
 * @brief   16 位循环冗余校验（CRC-16 / Modbus）动态查表法实现
 * @note    首次调用时根据 CRC_POLY_16 (0xA001) 在 RAM 中生成 256 项查表，
 *          随后以字节查表异或的方式高效完成整包或流式 CRC-16 计算。
 ******************************************************************************
 */
#include "crc16.h"

/** @brief 查表数组是否已完成初始化标志位（0: 未初始化，1: 已初始化） */
static uint8_t crc_tab16_init = 0;
/** @brief 256 项 CRC-16 查表数组（运行时由 init_crc16_tab 生成，占用 512 字节 RAM） */
static uint16_t crc_tab16[256];

/**
 * @brief  计算输入字节数组的 16 位 CRC 校验值
 * @param  input_str 待校验数据首地址（为 NULL 时直接返回 CRC_START_16）
 * @param  num_bytes 待校验字节长度
 * @return uint16_t  16 位 CRC 校验结果
 */
uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t crc;
    const uint8_t *ptr;
    uint16_t a;
    if (!crc_tab16_init)
        init_crc16_tab();
    crc = CRC_START_16;
    ptr = input_str;
    if (ptr != NULL)
        for (a = 0; a < num_bytes; a++)
        {
            // LSB-first 查表迭代：低 8 位与当前字节异或后查表，再与原 CRC 高 8 位异或
            crc = (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)*ptr++) & 0x00FF];
        }
    return crc;
}

/**
 * @brief  计算输入字节数组的 16 位 Modbus CRC 校验值
 * @param  input_str 待校验数据首地址（为 NULL 时直接返回 CRC_START_MODBUS）
 * @param  num_bytes 待校验字节长度
 * @return uint16_t  16 位 Modbus CRC 校验结果
 * @note   当前 CRC_START_16 与 CRC_START_MODBUS 均为 0xFFFF，故本函数结果与 crc_16 一致
 */
uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t crc;
    const uint8_t *ptr;
    uint16_t a;

    if (!crc_tab16_init)
        init_crc16_tab();

    crc = CRC_START_MODBUS;
    ptr = input_str;
    if (ptr != NULL)
        for (a = 0; a < num_bytes; a++)
        {

            crc = (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)*ptr++) & 0x00FF];
        }
    return crc;
}

/**
 * @brief  按单字节增量更新 16 位 CRC 校验值
 * @param  crc 上一次计算得到的 CRC 值（首字节传入 CRC_START_16 或 CRC_START_MODBUS）
 * @param  c   当前参与校验的数据字节
 * @return uint16_t 更新后的 16 位 CRC 校验值
 */
uint16_t update_crc_16(uint16_t crc, uint8_t c)
{
    if (!crc_tab16_init)
        init_crc16_tab();
    return (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)c) & 0x00FF];
}

/**
 * @brief  生成 256 项 CRC-16 查表数组（crc_tab16）
 * @note   采用按位右移（LSB-first）配合反转多项式 CRC_POLY_16 (0xA001) 计算每个字节值 0~255
 *         对应的 16 位余数；首次调用任意 CRC-16 函数时自动触发，也可在启动阶段主动调用。
 */
void init_crc16_tab(void)
{
    uint16_t i;
    uint16_t j;
    uint16_t crc;
    uint16_t c;
    for (i = 0; i < 256; i++)
    {
        crc = 0;
        c = i;
        for (j = 0; j < 8; j++)
        {
            // 若最低位异或结果为 1，则右移 1 位后与反转多项式 0xA001 异或
            if ((crc ^ c) & 0x0001)
                crc = (crc >> 1) ^ CRC_POLY_16;
            else
                crc = crc >> 1;
            c = c >> 1;
        }
        crc_tab16[i] = crc;
    }
    crc_tab16_init = 1;
}
