/**
 * @file crc16.cpp
 * @brief 16 位循环冗余校验（CRC-16 / Modbus）编译期查表法实现（纯 C++20）
 * @note  查表在编译期由 constexpr 生成并存放于只读存储区，零 RAM 占用且天然线程/中断安全。
 */

#include "crc16.hpp"

#include <array>

namespace alg::crc {

namespace {

/**
 * @brief 编译期生成 LSB-first 反射多项式（kPoly16）的 256 项 CRC-16 查表数组
 */
constexpr std::array<uint16_t, 256> makeCrc16Table()
{
    std::array<uint16_t, 256> table{};
    for (uint16_t i = 0; i < 256; ++i)
    {
        uint16_t crc = 0;
        uint16_t c = i;
        for (uint16_t j = 0; j < 8; ++j)
        {
            if (((crc ^ c) & 0x0001U) != 0U)
            {
                crc = static_cast<uint16_t>((crc >> 1) ^ kPoly16);
            }
            else
            {
                crc = static_cast<uint16_t>(crc >> 1);
            }
            c = static_cast<uint16_t>(c >> 1);
        }
        table[i] = crc;
    }
    return table;
}

constexpr std::array<uint16_t, 256> kCrcTab16 = makeCrc16Table();

} // namespace

/**
 * @brief 计算字节序列的标准 CRC-16 校验值（初始值 kStart16 = 0x0000）
 * @param input_str 输入数据缓冲区指针（nullptr 时直接返回初始值）
 * @param num_bytes 输入字节长度
 * @return 16 位 CRC 校验值
 */
uint16_t crc16(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t crc = kStart16;
    if (input_str != nullptr)
    {
        for (uint16_t i = 0; i < num_bytes; ++i)
        {
            crc = static_cast<uint16_t>((crc >> 8) ^
                                        kCrcTab16[(crc ^ static_cast<uint16_t>(input_str[i])) & 0x00FFU]);
        }
    }
    return crc;
}

/**
 * @brief 计算字节序列的 CRC-16/Modbus 校验值（初始值 kStartModbus = 0xFFFF）
 * @param input_str 输入数据缓冲区指针（nullptr 时直接返回初始值）
 * @param num_bytes 输入字节长度
 * @return 16 位 Modbus CRC 校验值
 */
uint16_t crcModbus(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t crc = kStartModbus;
    if (input_str != nullptr)
    {
        for (uint16_t i = 0; i < num_bytes; ++i)
        {
            crc = static_cast<uint16_t>((crc >> 8) ^
                                        kCrcTab16[(crc ^ static_cast<uint16_t>(input_str[i])) & 0x00FFU]);
        }
    }
    return crc;
}

/**
 * @brief 单字节流式增量更新 CRC-16 校验值
 * @param crc 当前累积 CRC 值
 * @param c   新输入字节
 * @return 更新后的 16 位 CRC 值
 */
uint16_t updateCrc16(uint16_t crc, uint8_t c)
{
    return static_cast<uint16_t>((crc >> 8) ^
                                 kCrcTab16[(crc ^ static_cast<uint16_t>(c)) & 0x00FFU]);
}

/**
 * @brief 兼容旧接口的空初始化函数（查表已为编译期 constexpr 常量）
 */
void initCrc16Tab()
{
    /* 查表已在编译期生成，无需运行时初始化 */
}

} // namespace alg::crc
