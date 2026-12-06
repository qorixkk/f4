/**
 * @file crc16.cpp
 * @brief 16 位循环冗余校验（CRC-16 / Modbus）编译期查表法实现（纯 C++20）
 * @note  查表在编译期由 constexpr 生成并存放于只读存储区，零 RAM 占用且天然线程/中断安全。
 */

#include "crc16.hpp"

#include <array>

namespace alg::crc {

namespace {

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

uint16_t updateCrc16(uint16_t crc, uint8_t c)
{
    return static_cast<uint16_t>((crc >> 8) ^
                                 kCrcTab16[(crc ^ static_cast<uint16_t>(c)) & 0x00FFU]);
}

void initCrc16Tab()
{
    /* 查表已在编译期生成，无需运行时初始化 */
}

} // namespace alg::crc
